from machine import Pin, PWM, ADC, disable_irq, enable_irq
from math import exp, sin, pi
import sys, select, time, random
import micropython

# =====================================================================
#  CONFIGURACIÓN GENERAL Y HARDWARE
# =====================================================================
REPETIR_SECUENCIA = 1           # cuántas veces repite toda la secuencia
CUENTA_REGRESIVA = 3            # segundos de espera antes de mover el motor
GUARDAR_LOG = False             # True = guarda log.csv en la placa

# "secuencia" | "manual" | "posicion"
MODO = "secuencia"

# ---------- Pines ----------
PIN_RPWM, PIN_LPWM = 25, 26
PIN_R_EN, PIN_L_EN = 27, 14
PIN_ENC_A, PIN_ENC_B = 32, 33
PIN_ACS = 34                    # ACS712 (divisor 10k/20k)
PIN_SENSOR = 18                 # sensor infrarrojo (marca del cero)

# ---------- Sensor ACS712 ----------
SENSIBILIDAD = 0.066         # V/A: 0.185 (5 A), 0.100 (20 A), 0.066 (30 A)
FACTOR_DIVISOR = 20000 / (10000 + 20000)
MUESTRAS_ADC = 100
SENTIDO_CORRIENTE = 1           # -1 si sale negativa con potencia positiva

# ---------- Encoder ----------
PULSOS_POR_VUELTA = 370
MIN_PULSO_US = 30               # Filtro de antirrebote para no perder pulsos
SENTIDO_ENCODER = 1             # -1 si las RPM salen con signo contrario
FILTRO_RPM = 0.5                # Suavizado de lectura (0.5 amortigua ruido visual)

# ---------- Motor / control ----------
SENTIDO_GIRO = 1                # -1 invierte el sentido de giro físico
FREC_PWM = 20000
TS_MS = 100                     # periodo de muestreo
RPM_MAX_ESTIMADA = 170          # RPM al 100 % de PWM
RPM_ZONA_MUERTA = 8             # por debajo de esto apaga el motor
PAUSA_INVERSION_MS = 200        # pausa al invertir el sentido (protege el driver)

CONTROL = "pid"                 # "pid" | "escalon" | "abierto"
LIMITE_CORRECCION = 20          # % máximo que suma el PID/escalón
AJUSTE = 1.0                    # (escalon) % que cambia la corrección por periodo
TOLERANCIA_RPM = 3              # (escalon) zona sin corrección

# Ganancias PID (kp, ki, kd) ajustadas para minimizar sobretiro y ruido
PID_DEFECTO = (0.28, 0.5, 0.03)
PID_POR_PERFIL = {
    "rampa":       (0.28, 0.5, 0.03),
    "cuadrada":    (0.35, 0.4, 0.02),
    "mantener":    (0.25, 0.6, 0.02),
    "seno":        (0.28, 0.4, 0.03),
    "trapecio":    (0.25, 0.5, 0.03),
    "diente":      (0.25, 0.4, 0.03),
    "gauss":       (0.28, 0.5, 0.03),
    "exponencial": (0.30, 0.5, 0.03),
    "aleatorio":   (0.35, 0.3, 0.03),
}

# ---------- Posición ----------
USAR_SENSOR_CERO = True
SENTIDO_BUSQUEDA = -1
POTENCIA_BUSQUEDA = 55
DETECTA_EN = 0
POTENCIA_POSICION = 25
POT_MIN_POSICION = 28
POS_PID = (0.65, 0.02, 0.04)
TS_POS_MS = 20
TOLERANCIA_GRADOS = 1
VEL_ASENTADO = 15
MUESTRAS_ESTABLE = 5
TIMEOUT_POSICION = 8

# ---------- Manual ----------
PASO_RAMPA = 10

# Secuencia por defecto si el usuario decide no ingresar una nueva
SECUENCIA = [
    ("buscar_cero", {}),
    ("posicion",    dict(grados=0, absoluto=True)),
    ("posicion",    dict(grados=90, absoluto=True)),
    ("rampa",       dict(rpm_inicial=0, rpm_final=100, duracion=5)),
    ("cuadrada",    dict(rpm_alto=100, rpm_bajo=0, t_alto=2, t_bajo=2, ciclos=2)),
    ("mantener",    dict(rpm=30, duracion=10)),
]


# =====================================================================
#  Hardware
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


# Optimización de velocidad para la interrupción
@micropython.native  # Acelera la ejecución a código nativo
def contar_pulso(pin):
    global contador, ultimo_pulso_us
    ahora = time.ticks_us()
    if time.ticks_diff(ahora, ultimo_pulso_us) < MIN_PULSO_US:
        return
    ultimo_pulso_us = ahora
    # Lectura rápida directa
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
    potencia = max(-100, min(100, potencia))
    duty = int(abs(potencia) * 65535 / 100)
    if potencia >= 0:
        lpwm.duty_u16(0)
        rpwm.duty_u16(duty)
    else:
        rpwm.duty_u16(0)
        lpwm.duty_u16(duty)


pot_actual = 0


def girar(potencia):
    global pot_actual
    pot_actual = potencia
    mover_motor(SENTIDO_GIRO * potencia)


def voltaje_sensor():
    total = 0
    for _ in range(MUESTRAS_ADC):
        total += adc.read() * 3.3 / 4095
        time.sleep_us(100)
    v_medido = total / MUESTRAS_ADC
    return v_medido / FACTOR_DIVISOR


# Cero del ACS712 con el motor parado
time.sleep_ms(500)
_t0 = time.ticks_ms()
v_cero = voltaje_sensor()
t_lectura_ms = time.ticks_diff(time.ticks_ms(), _t0)
escala_vcc = (2 * v_cero) / 5.0 if v_cero > 0 else 1.0


def leer_corriente():
    return SENTIDO_CORRIENTE * (voltaje_sensor() - v_cero) / (SENSIBILIDAD * escala_vcc)


# =====================================================================
#  Medición, registro y control
# =====================================================================
rpm = 0.0
dt_s = TS_MS / 1000
cuenta_ant = 0
t_ant = 0
cuenta_cero = 0
prox_tick = 0
t_global_ini = 0
seg_actual = ""
log = None


def tiempo_global():
    return time.ticks_diff(time.ticks_ms(), t_global_ini) / 1000


def grados():
    return SENTIDO_GIRO * (leer_contador() - cuenta_cero) * 360 / PULSOS_POR_VUELTA


def fijar_cero():
    global cuenta_cero
    cuenta_cero = leer_contador()


def esperar_periodo():
    global prox_tick
    resto = time.ticks_diff(prox_tick, time.ticks_ms()) - t_lectura_ms
    if resto > 0:
        time.sleep_ms(resto)
    prox_tick = time.ticks_add(prox_tick, TS_MS)
    if time.ticks_diff(prox_tick, time.ticks_ms()) < 0:
        prox_tick = time.ticks_add(time.ticks_ms(), TS_MS)


def muestrear(esperar=True):
    global cuenta_ant, t_ant, rpm, dt_s
    if esperar:
        esperar_periodo()
    corriente = leer_corriente()
    ahora = time.ticks_ms()
    dt = time.ticks_diff(ahora, t_ant) / 1000
    t_ant = ahora
    cuenta = leer_contador()
    if dt > 0:
        dt_s = dt
        bruta = SENTIDO_GIRO * (cuenta - cuenta_ant) / PULSOS_POR_VUELTA / dt * 60
        rpm += FILTRO_RPM * (bruta - rpm)
    cuenta_ant = cuenta
    return corriente


def imprimir(rpm_objetivo, corriente):
    error = rpm_objetivo - rpm
    pwm_pct = pot_actual
    print(f"{rpm_objetivo:.1f}, {rpm:.1f}, {error:.1f}, {pwm_pct:.1f}, {corriente:.2f}")
    if log:
        log.write(f"{tiempo_global():.3f},{seg_actual},{rpm_objetivo:.1f},{rpm:.1f},{error:.1f},{pwm_pct:.1f},{corriente:.3f},{grados():.1f}\n")


def limitar(x, tope):
    return max(-tope, min(tope, x))


class PID:
    def __init__(self, kp, ki, kd, limite):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.limite = limite
        self.integ = 0.0
        self.prev = 0.0

    def reiniciar(self, medicion):
        self.integ = 0.0
        self.prev = medicion

    def calcular(self, error, medicion, dt):
        self.integ = limitar(self.integ + self.ki * error * dt, self.limite)
        deriv = -(medicion - self.prev) / dt if dt > 0 else 0.0
        self.prev = medicion
        return limitar(self.kp * error + self.integ + self.kd * deriv, self.limite)


def calcular_potencia(rpm_obj, st, pid):
    if abs(rpm_obj) < RPM_ZONA_MUERTA:
        st["corr"] = 0.0
        pid.reiniciar(rpm)
        return 0
    potencia = rpm_obj * 100 / RPM_MAX_ESTIMADA
    error = rpm_obj - rpm
    if CONTROL == "pid":
        potencia += pid.calcular(error, rpm, dt_s)
    elif CONTROL == "escalon":
        if error > TOLERANCIA_RPM:
            st["corr"] += AJUSTE
        elif error < -TOLERANCIA_RPM:
            st["corr"] -= AJUSTE
        st["corr"] = limitar(st["corr"], LIMITE_CORRECCION)
        potencia += st["corr"]
    return limitar(potencia, 100)


def correr(rpm_fn, duracion, nombre="", ganancias=None):
    global seg_actual, prox_tick
    seg_actual = nombre
    kp, ki, kd = ganancias or PID_DEFECTO
    pid = PID(kp, ki, kd, LIMITE_CORRECCION)
    pid.reiniciar(rpm)
    st = {"corr": 0.0}
    pot_ant = 0
    prox_tick = time.ticks_add(time.ticks_ms(), TS_MS)
    t_seg = time.ticks_ms()
    while True:
        t = time.ticks_diff(time.ticks_ms(), t_seg) / 1000
        if duracion is not None and t >= duracion:
            break
        rpm_obj = rpm_fn(t)
        potencia = calcular_potencia(rpm_obj, st, pid)
        if potencia * pot_ant < 0:
            girar(0)
            time.sleep_ms(PAUSA_INVERSION_MS)
            prox_tick = time.ticks_add(time.ticks_ms(), TS_MS)
        pot_ant = potencia
        girar(potencia)
        corriente = muestrear()
        imprimir(rpm_obj, corriente)


# =====================================================================
#  Perfiles
# =====================================================================
def p_rampa(rpm_inicial=0, rpm_final=170, duracion=8.0, mantener=0.0):
    def f(t):
        if t >= duracion:
            return rpm_final
        return rpm_inicial + (rpm_final - rpm_inicial) * t / duracion
    return f, duracion + mantener


def p_cuadrada(rpm_alto=100, rpm_bajo=0, t_alto=2.0, t_bajo=2.0, ciclos=5):
    periodo = t_alto + t_bajo
    return (lambda t: rpm_alto if (t % periodo) < t_alto else rpm_bajo), ciclos * periodo


def p_mantener(rpm=30, duracion=10):
    return (lambda t: rpm), duracion


def p_seno(rpm_pico=100, periodo=10, ciclos=2):
    return (lambda t: rpm_pico * sin(2 * pi * t / periodo)), ciclos * periodo


def p_trapecio(rpm_min=15.0, rpm_max=155.0, t_rampa=2.0, t_meseta=3.0, ciclos=3):
    periodo = 2 * t_rampa + 2 * t_meseta
    def f(t):
        tf = t % periodo
        if tf < t_rampa:
            return rpm_min + (rpm_max - rpm_min) * tf / t_rampa
        if tf < t_rampa + t_meseta:
            return rpm_max
        if tf < 2 * t_rampa + t_meseta:
            return rpm_max - (rpm_max - rpm_min) * (tf - t_rampa - t_meseta) / t_rampa
        return rpm_min
    return f, ciclos * periodo


def p_diente(rpm_pico=120, periodo=6, dientes=4, subida=True):
    def f(t):
        frac = (t % periodo) / periodo
        return rpm_pico * (frac if subida else 1 - frac)
    return f, dientes * periodo


def p_gauss(rpm_pico=120, duracion=12, sigma=1.5, campanas=1):
    mu = duracion / 2
    def f(t):
        tc = t % duracion
        return rpm_pico * exp(-((tc - mu) ** 2) / (2 * sigma ** 2))
    return f, campanas * duracion


def p_exponencial(tipo="carga", rpm_pico=170, tau=0.5, duracion=4, repeticiones=1):
    def f(t):
        tc = t % duracion
        if tipo == "carga":
            return rpm_pico * (1 - exp(-tc / tau))
        if tipo == "descarga":
            return rpm_pico * exp(-tc / tau)
        return rpm_pico * (exp(tc / tau) - 1) / (exp(duracion / tau) - 1)
    return f, repeticiones * duracion


def p_aleatorio(rpm_min=30, rpm_max=170, cambia_cada=0.1, duracion=60):
    est = {"valor": 0, "prox": 0.0, "t": 0.0}
    def f(t):
        if t < est["t"]:
            est["prox"] = 0.0
        est["t"] = t
        if t >= est["prox"]:
            est["valor"] = random.randint(int(rpm_min), int(rpm_max))
            est["prox"] = t + cambia_cada
        return est["valor"]
    return f, duracion


PERFILES = {
    "rampa": p_rampa, "cuadrada": p_cuadrada, "mantener": p_mantener,
    "seno": p_seno, "trapecio": p_trapecio, "diente": p_diente,
    "gauss": p_gauss, "exponencial": p_exponencial, "aleatorio": p_aleatorio,
}


# =====================================================================
#  Posición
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


def grados_actual():
    return grados()


def ir_a_posicion(grados, absoluto=True, ganancias=None):
    global seg_actual, prox_tick, cuenta_ant, t_ant
    seg_actual = "posicion"
    inicio = grados_actual()
    if absoluto:
        objetivo = inicio + ((grados - inicio + 180) % 360 - 180)
    else:
        objetivo = inicio + grados

    kp, ki, kd = ganancias or POS_PID
    pid = PID(kp, ki, kd, POTENCIA_POSICION)
    pid.reiniciar(inicio)

    cuenta_ant = leer_contador()
    t_ant = time.ticks_ms()
    t_ini = t_ant
    t_lazo = t_ini
    prox_tick = time.ticks_add(t_ini, TS_MS)
    pos_ant = inicio
    estables = 0
    while time.ticks_diff(time.ticks_ms(), t_ini) < TIMEOUT_POSICION * 1000:
        ahora = time.ticks_ms()
        dt = time.ticks_diff(ahora, t_lazo) / 1000
        if dt >= TS_POS_MS / 1000:
            t_lazo = ahora
            pos = grados_actual()
            err = objetivo - pos
            vel = (pos - pos_ant) / dt if dt > 0 else 0
            pos_ant = pos
            if abs(err) <= TOLERANCIA_GRADOS and abs(vel) < VEL_ASENTADO:
                estables += 1
                if estables >= MUESTRAS_ESTABLE:
                    break
            else:
                estables = 0
            u = pid.calcular(err, pos, dt)
            if abs(err) <= TOLERANCIA_GRADOS or u * err <= 0:
                u = 0
            else:
                signo = 1 if err > 0 else -1
                u = signo * max(abs(u), POT_MIN_POSICION)
            girar(u)
        if time.ticks_diff(ahora, prox_tick) >= 0:
            corriente = muestrear(esperar=False)
            imprimir(pot_actual * RPM_MAX_ESTIMADA / 100, corriente)
            prox_tick = time.ticks_add(prox_tick, TS_MS)
        time.sleep_ms(2)
    girar(0)
    correr(lambda t: 0, 0.3, "asentar")


# =====================================================================
#  Interfaz de usuario para crear la secuencia por terminal
# =====================================================================
def solicitar_float(msj, defecto=0.0):
    val = input(f"{msj} [{defecto}]: ").strip()
    if not val:
        return float(defecto)
    return float(val.replace(",", "."))


def solicitar_int(msj, defecto=1):
    val = input(f"{msj} [{defecto}]: ").strip()
    if not val:
        return int(defecto)
    return int(val)


def solicitar_bool(msj, defecto=True):
    val = input(f"{msj} (s/n) [{'s' if defecto else 'n'}]: ").strip().lower()
    if not val:
        return defecto
    return val.startswith("s")

def pedir_secuencia_usuario():
    print("\n" + "="*50)
    print("      CONFIGURADOR DE SECUENCIA INTERACTIVO")
    print("="*50)
    print("1. Usar secuencia precargada en código")
    print("2. Crear una nueva secuencia personalizada")
    op = input("Selecciona opción (1/2) [1]: ").strip()
    
    if op != "2":
        return SECUENCIA  # <--- CORREGIDO AQUÍ (usaba SECUENCA_NUEVA)

    nueva_secuencia = []
    
    opciones = {
        "1": "buscar_cero",
        "2": "posicion",
        "3": "rampa",
        "4": "cuadrada",
        "5": "mantener",
        "6": "seno",
        "7": "trapecio",
        "8": "diente",
        "9": "gauss",
        "10": "pausa"
    }

    while True:
        print("\n--- AGREGAR PASO A LA SECUENCIA ---")
        print("1. Buscar Cero (Sensor)")
        print("2. Ir a Posición (Grados)")
        print("3. Rampa de RPM")
        print("4. Onda Cuadrada")
        print("5. Mantener RPM constante")
        print("6. Onda Senoidal")
        print("7. Trapecio")
        print("8. Diente de Sierra")
        print("9. Gauss")
        print("10. Pausa")
        print("0. FIN DE SECUENCIA Y EJECUTAR")
        
        sel = input("Selecciona un paso (0-10): ").strip()
        if sel == "0":
            if not nueva_secuencia:
                print("¡La secuencia no puede estar vacía! Agrega al menos un paso.")
                continue
            break

        if sel not in opciones:
            print("Opción inválida.")
            continue

        tipo = opciones[sel]
        params = {}

        if tipo == "buscar_cero":
            print("-> Agregado: Buscar cero con sensor")
        
        elif tipo == "posicion":
            params["grados"] = solicitar_float("Ángulo en grados", 90.0)
            params["absoluto"] = solicitar_bool("¿Absoluto respecto al cero?", True)

        elif tipo == "rampa":
            params["rpm_inicial"] = solicitar_float("RPM Inicial", 0.0)
            params["rpm_final"] = solicitar_float("RPM Final", 100.0)
            params["duracion"] = solicitar_float("Duración (s)", 5.0)

        elif tipo == "cuadrada":
            params["rpm_alto"] = solicitar_float("RPM Alto", 100.0)
            params["rpm_bajo"] = solicitar_float("RPM Bajo", 0.0)
            params["t_alto"] = solicitar_float("Tiempo en alto (s)", 2.0)
            params["t_bajo"] = solicitar_float("Tiempo en bajo (s)", 2.0)
            params["ciclos"] = solicitar_int("Número de ciclos", 2)

        elif tipo == "mantener":
            params["rpm"] = solicitar_float("RPM a mantener", 30.0)
            params["duracion"] = solicitar_float("Duración (s)", 10.0)

        elif tipo == "seno":
            params["rpm_pico"] = solicitar_float("RPM Pico", 100.0)
            params["periodo"] = solicitar_float("Periodo (s)", 10.0)
            params["ciclos"] = solicitar_int("Número de ciclos", 2)

        elif tipo == "trapecio":
            params["rpm_min"] = solicitar_float("RPM Mínima", 15.0)
            params["rpm_max"] = solicitar_float("RPM Máxima", 120.0)
            params["t_rampa"] = solicitar_float("Tiempo de Rampa (s)", 2.0)
            params["t_meseta"] = solicitar_float("Tiempo de Meseta (s)", 3.0)
            params["ciclos"] = solicitar_int("Número de ciclos", 2)

        elif tipo == "diente":
            params["rpm_pico"] = solicitar_float("RPM Pico", 100.0)
            params["periodo"] = solicitar_float("Periodo (s)", 5.0)
            params["dientes"] = solicitar_int("Número de dientes", 3)

        elif tipo == "gauss":
            params["rpm_pico"] = solicitar_float("RPM Pico", 100.0)
            params["duracion"] = solicitar_float("Duración (s)", 8.0)

        elif tipo == "pausa":
            params["duracion"] = solicitar_float("Duración de la pausa (s)", 2.0)

        nueva_secuencia.append((tipo, params))
        print(f"Paso '{tipo}' agregado exitosamente. Pasos totales actuales: {len(nueva_secuencia)}")

    return nueva_secuencia

# =====================================================================
#  Ejecución
# =====================================================================
PARAMS_POSICION = ("grados", "absoluto")


def separar_pid(params, nombre):
    resto = {}
    ganancias = None
    for k in params:
        if k == "pid":
            ganancias = params[k]
        else:
            resto[k] = params[k]
    if ganancias is None:
        if nombre == "posicion":
            ganancias = POS_PID
        else:
            ganancias = PID_POR_PERFIL.get(nombre, PID_DEFECTO)
    if len(ganancias) != 3:
        raise ValueError(nombre + ": pid debe ser (kp, ki, kd)")
    return resto, ganancias


def validar(secuencia):
    for nombre, params in secuencia:
        resto, _ = separar_pid(params, nombre)
        if nombre in ("posicion", "pausa", "buscar_cero"):
            if nombre == "posicion":
                for k in resto:
                    if k not in PARAMS_POSICION:
                        raise ValueError("posicion: parámetro desconocido '" + k + "'")
        elif nombre in PERFILES:
            PERFILES[nombre](**resto)
        else:
            raise ValueError("perfil desconocido '" + nombre + "'")


def ejecutar(secuencia):
    global cuenta_ant, t_ant
    for _ in range(REPETIR_SECUENCIA):
        for nombre, params in secuencia:
            resto, g = separar_pid(params, nombre)
            if nombre == "buscar_cero":
                print("Buscando marca de cero...")
                if buscar_cero():
                    fijar_cero()
                    cuenta_ant = leer_contador()
                    t_ant = time.ticks_ms()
                    print("Cero encontrado y fijado a 0°")
                else:
                    print("Error: No se detectó la marca de cero.")
            elif nombre == "posicion":
                ir_a_posicion(ganancias=g, **resto)
            elif nombre == "pausa":
                correr(lambda t: 0, resto.get("duracion", 1), "pausa")
            else:
                f, dur = PERFILES[nombre](**resto)
                correr(f, dur, nombre, g)
    girar(0)


def modo_manual():
    sondeo = select.poll()
    sondeo.register(sys.stdin, select.POLLIN)
    print("Escribe una potencia (-100 a 100) y Enter. 0 = parar.")
    print("potencia_esperada, potencia_real, rpm, error, corriente")
    objetivo = 0
    actual = 0
    while True:
        if sondeo.poll(0):
            try:
                objetivo = limitar(float(sys.stdin.readline().strip()), 100)
            except ValueError:
                print("Escribe un número entre -100 y 100")
        if actual < objetivo:
            actual = min(actual + PASO_RAMPA, objetivo)
        elif actual > objetivo:
            actual = max(actual - PASO_RAMPA, objetivo)
        girar(actual)
        corriente = muestrear()
        error = (objetivo * RPM_MAX_ESTIMADA / 100) - rpm
        print(f"{objetivo:.1f}, {actual:.1f}, {rpm:.1f}, {error:.1f}, {corriente:.2f}")


def modo_posicion():
    print("Escribe grados (ir a ese ángulo), 'r90' (girar 90 desde aquí),")
    print("'c' = buscar cero con el sensor, 'q' = salir.")
    while True:
        txt = input("Posición actual " + str(round(grados() % 360, 1)) + "° -> ").strip().lower()
        if txt in ("q", "salir"):
            break
        if txt in ("c", "cero"):
            if buscar_cero():
                fijar_cero()
            continue
        try:
            if txt.startswith("r"):
                ir_a_posicion(float(txt[1:].replace(",", ".")), absoluto=False)
            else:
                ir_a_posicion(float(txt.replace(",", ".")), absoluto=True)
        except ValueError:
            print("Escribe un número, 'r90', 'c' o 'q'.")


# ---------- Programa principal ----------
try:
    if MODO == "secuencia":
        SECUENCIA = pedir_secuencia_usuario()
        validar(SECUENCIA)

    cuenta_ant = leer_contador()
    t_ant = time.ticks_ms()
    fijar_cero()

    if USAR_SENSOR_CERO or MODO == "posicion":
        print("Buscando el cero con el sensor...")
        if buscar_cero():
            fijar_cero()
            cuenta_ant = leer_contador()
            t_ant = time.ticks_ms()
        else:
            print("No se detectó la marca. Revisa sensor, marca y DETECTA_EN.")
            if USAR_SENSOR_CERO:
                raise SystemExit

    if MODO == "secuencia":
        for n in range(CUENTA_REGRESIVA, 0, -1):
            print("Inicia en", n)
            time.sleep(1)
        if GUARDAR_LOG:
            log = open("log.csv", "w")
            log.write("t_s,segmento,rpm_objetivo,rpm_real,error_rpm,pwm_pct,corriente_A,grados\n")
        t_global_ini = time.ticks_ms()
        print("rpm_objetivo, rpm_real, error_rpm, pwm_pct, corriente")
        ejecutar(SECUENCIA)
    elif MODO == "manual":
        modo_manual()
    elif MODO == "posicion":
        modo_posicion()
except SystemExit:
    pass
except KeyboardInterrupt:
    print("\nDetenido por el usuario")
except (ValueError, TypeError) as e:
    print("Error en la secuencia:", e)
finally:
    mover_motor(0)
    rpwm.deinit()
    lpwm.deinit()
    if log:
        log.flush()
        log.close()