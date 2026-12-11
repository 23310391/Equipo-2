from machine import Pin, PWM, ADC, disable_irq, enable_irq
import sys, select, time
import micropython

# =====================================================================
#  CONFIGURACIÓN DE HARDWARE Y PARÁMETROS
# =====================================================================
# ---------- Pines ----------
PIN_RPWM, PIN_LPWM = 25, 26
PIN_R_EN, PIN_L_EN = 27, 14
PIN_ENC_A, PIN_ENC_B = 32, 33
PIN_ACS = 34                    # ACS712 conectado directo a 3.3V (sin resistencias)
PIN_SENSOR = 18                 # Sensor infrarrojo (marca de inicio / cero)

# ---------- Sensor de inicio (Cero) ----------
USAR_SENSOR_CERO = True
SENTIDO_BUSQUEDA = -1           # 1 o -1 según hacia dónde busque la marca
POTENCIA_BUSQUEDA = 55        # % de PWM para buscar el inicio
DETECTA_EN = 0                  # Estado lógico del sensor al detectar (0 o 1)

# ---------- Sensor ACS712 (Alimentado a 3.3V directo) ----------
SENSIBILIDAD = 0.066           # Ajustado a acs de 30A (66 mV/A) con alimentación de 3.3V
MUESTRAS_ADC = 120              # Promedio de muestras por lectura
FILTRO_CORRIENTE = 0.35         # Filtro pasa-bajas (0.1 a 1.0)
SENTIDO_CORRIENTE = 1           # -1 si la corriente sale negativa con giro positivo

# ---------- Motor y Control PI de Torque ----------
SENTIDO_GIRO = 1                # -1 invierte el sentido de giro físico
FREC_PWM = 20000
TS_MS = 40                      # Periodo de muestreo del lazo PI (ms)

KT_MOTOR = 0.2317               # Constante de torque Kt en N·m/A (calculada con la datasheet del motor)
TORQUE_MAX = 0.50               # Límite máximo de torque objetivo (N·m)
PI_TORQUE = (18.0, 45.0)        # Ganancias (Kp, Ki) del lazo de corriente

# ---------- Encoder ----------
PULSOS_POR_VUELTA = 374
MIN_PULSO_US = 30
SENTIDO_ENCODER = 1


# =====================================================================
#  INICIALIZACIÓN DE HARDWARE
# =====================================================================
Pin(PIN_R_EN, Pin.OUT).value(1)
Pin(PIN_L_EN, Pin.OUT).value(1)
rpwm = PWM(Pin(PIN_RPWM), freq=FREC_PWM, duty_u16=0)
lpwm = PWM(Pin(PIN_LPWM), freq=FREC_PWM, duty_u16=0)
sensor = Pin(PIN_SENSOR, Pin.IN)

enc_a = Pin(PIN_ENC_A, Pin.IN, Pin.PULL_UP)
enc_b = Pin(PIN_ENC_B, Pin.IN, Pin.PULL_UP)

adc = ADC(Pin(PIN_ACS))
adc.atten(ADC.ATTN_11DB)

contador = 0
ultimo_pulso_us = 0
cuenta_cero = 0


@micropython.native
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


def fijar_cero():
    global cuenta_cero
    cuenta_cero = leer_contador()


def mover_motor(potencia):
    potencia = max(-100.0, min(100.0, potencia))
    duty = int(abs(potencia) * 65535 / 100)
    if potencia >= 0:
        lpwm.duty_u16(0)
        rpwm.duty_u16(duty)
    else:
        rpwm.duty_u16(0)
        lpwm.duty_u16(duty)


def girar(potencia):
    mover_motor(SENTIDO_GIRO * potencia)


# =====================================================================
#  SENSOR DE INICIO (HOMING)
# =====================================================================
def sensor_detecta():
    for _ in range(3):
        if sensor.value() != DETECTA_EN:
            return False
        time.sleep_ms(1)
    return True


def buscar_cero(tiempo_max=6):
    girar(SENTIDO_BUSQUEDA * POTENCIA_BUSQUEDA)
    t_ini = time.ticks_ms()
    while sensor_detecta():
        if time.ticks_diff(time.ticks_ms(), t_ini) > tiempo_max * 1000:
            girar(0)
            return False
        time.sleep_ms(2)
    while not sensor_detecta():
        if time.ticks_diff(time.ticks_ms(), t_ini) > tiempo_max * 1000:
            girar(0)
            return False
        time.sleep_ms(1)
    girar(0)
    time.sleep_ms(300)
    return True


# =====================================================================
#  CALIBRACIÓN Y LECTURA ACS712 (3.3V DIRECTO)
# =====================================================================
def voltaje_sensor():
    total = 0
    for _ in range(MUESTRAS_ADC):
        total += adc.read()
    return (total / MUESTRAS_ADC) * 3.3 / 4095.0


def calibrar_offset_acs():
    mover_motor(0)
    time.sleep_ms(500)
    vc = voltaje_sensor()
    # Escala ratiométrica para alimentación de 3.3V (vc ≈ 1.65V -> escala ≈ 0.66)
    esc = (2.0 * vc) / 5.0 if vc > 0.5 else (3.3 / 5.0)
    return vc, esc


v_cero, escala_vcc = calibrar_offset_acs()
corriente_filtrada = 0.0


def leer_corriente():
    global corriente_filtrada
    v_medido = voltaje_sensor()
    i_cruda = SENTIDO_CORRIENTE * (v_medido - v_cero) / (SENSIBILIDAD * escala_vcc)
    corriente_filtrada += FILTRO_CORRIENTE * (i_cruda - corriente_filtrada)
    return corriente_filtrada


# =====================================================================
#  CONTROLADOR PI DE CORRIENTE / TORQUE
# =====================================================================
class ControlPI:
    def __init__(self, kp, ki, limite):
        self.kp = kp
        self.ki = ki
        self.limite = limite
        self.integ = 0.0

    def reiniciar(self):
        self.integ = 0.0

    def calcular(self, error, dt):
        self.integ = max(-self.limite, min(self.limite, self.integ + self.ki * error * dt))
        salida = self.kp * error + self.integ
        return max(-self.limite, min(self.limite, salida))


# =====================================================================
#  CLASE 1 Y CLASE 2
# =====================================================================
def clase1_calibracion(sondeo):
    print("\n--- CLASE 1: MEDICIÓN Y CALIBRACIÓN DE Kt ---")
    print("Escribe un PWM (-100 a 100) y Enter para sostener la carga (0 = parar, 'q' = salir).")
    print("Corriente_A,Torque_Estimado_Nm")

    pwm_manual = 0.0
    t_ant = time.ticks_ms()

    while True:
        if sondeo.poll(0):
            linea = sys.stdin.readline().strip().lower()
            if linea in ("q", "salir"):
                break
            try:
                pwm_manual = max(-100.0, min(100.0, float(linea.replace(",", "."))))
            except ValueError:
                pass

        girar(pwm_manual)
        corriente = leer_corriente()
        torque_est = KT_MOTOR * corriente

        # Salida para MicroPico Plotter
        print(f"{corriente:.3f},{torque_est:.4f}")
        
        # Mantener periodo de muestreo constante
        transcurrido = time.ticks_diff(time.ticks_ms(), t_ant)
        if transcurrido < TS_MS:
            time.sleep_ms(TS_MS - transcurrido)
        t_ant = time.ticks_ms()


def clase2_control_torque(sondeo):
    print("\n--- CLASE 2: CONTROL PI DE TORQUE ---")
    print(f"Escribe el TORQUE OBJETIVO en N·m (-{TORQUE_MAX} a {TORQUE_MAX}) y Enter (0 = parar, 'q' = salir).")
    print("Torque_Objetivo_Nm,Torque_Estimado_Nm")

    kp, ki = PI_TORQUE
    pi_corriente = ControlPI(kp, ki, 100.0)
    torque_obj = 0.0
    t_ant = time.ticks_ms()

    while True:
        if sondeo.poll(0):
            linea = sys.stdin.readline().strip().lower()
            if linea in ("q", "salir"):
                break
            try:
                val = float(linea.replace(",", "."))
                torque_obj = max(-TORQUE_MAX, min(TORQUE_MAX, val))
                if abs(torque_obj) < 1e-4:
                    pi_corriente.reiniciar()
            except ValueError:
                pass

        ahora = time.ticks_ms()
        dt = time.ticks_diff(ahora, t_ant) / 1000.0
        if dt <= 0:
            dt = TS_MS / 1000.0
        t_ant = ahora

        corriente_med = leer_corriente()
        torque_est = KT_MOTOR * corriente_med

        if abs(torque_obj) < 1e-4:
            pwm_salida = 0.0
            pi_corriente.reiniciar()
        else:
            corriente_obj = torque_obj / KT_MOTOR
            error_i = corriente_obj - corriente_med
            pwm_salida = pi_corriente.calcular(error_i, dt)

        girar(pwm_salida)

        # Salida para MicroPico Plotter
        print(f"{torque_obj:.4f},{torque_est:.4f}")

        # Esperar resto del periodo de muestreo
        resto = TS_MS - time.ticks_diff(time.ticks_ms(), t_ant)
        if resto > 0:
            time.sleep_ms(resto)


# =====================================================================
#  PROGRAMA PRINCIPAL
# =====================================================================
try:
    print(f"Offset ACS712 calibrado (3.3V): {v_cero:.3f} V")

    # 1. Ejecutar sensor de inicio al principio de todo
    if USAR_SENSOR_CERO:
        print("Buscando posición de inicio con sensor...")
        if buscar_cero():
            fijar_cero()
            print("Inicio encontrado y fijado a 0°.")
        else:
            print("Error: No se detectó la marca de inicio. Revisa sensor y DETECTA_EN.")
            raise SystemExit

    # 2. Seleccionar etapa del proyecto
    print("\nSelecciona modo de operación:")
    print("1. CLASE 1 - Medición de corriente y calibración de Kt")
    print("2. CLASE 2 - Control PI de torque")
    opcion = input("Opción (1/2) [2]: ").strip()

    sondeo = select.poll()
    sondeo.register(sys.stdin, select.POLLIN)

    if opcion == "1":
        clase1_calibracion(sondeo)
    else:
        clase2_control_torque(sondeo)

except SystemExit:
    pass
except KeyboardInterrupt:
    print("\nDetenido por el usuario.")
finally:
    mover_motor(0)
    rpwm.deinit()
    lpwm.deinit()