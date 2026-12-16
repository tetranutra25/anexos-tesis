#include <Arduino.h>
#include <QTRSensors16.h>
struct ControlProfile {
  float kp = 1.0f;
  float ti = 0.0f;
  float td = 0.08f;
  float kdFilterAlpha = 0.35f;
  float deadzoneNorm = 0.03f;
  float integralClampAbs = 50.0f;
  float pwmCrucero = 0.11f;
  float pwmMinCurva = 0.049f;
  float decaimientoCurva = 3.0f;
  float autoridadMaxima = 0.85f;
  float autoridadReversa = 0.30f;
  float umbralLineaFuerte = 0.55f;
  float umbralLineaMin = 0.30f;
  uint32_t timeoutLineaPerdidaMs = 500;
  float slewMaxPorSeg = 5.0f;
};
struct ParametrosGananciaAdaptativa {
  float gananciaBase = 0.3f;
  float gananciaMaxima = 0.8f;
  float kappaUmbralBajo = 0.005f;
  float kappaUmbralAlto = 0.016f;
  float alphaFiltroKappa = 0.2f;
  float slewMaxGananciaPorSeg = 1.0f;
};
struct ParametrosGobernadorVelocidad {
  float kappaUmbralBajo = 0.005f;
  float kappaUmbralAlto = 0.008f;
  float factorMinimo = 0.7f;
  float slewMaxFactorPorSeg = 2.0f;
};
struct ParametrosDesacopleCicloLimite {
  float kappaUmbralEntrada = 0.008f;
  float kappaUmbralSalida = 0.005f;
  uint32_t tiempoMinimoEnModoMs = 80;
  uint8_t ticksPromedioKappa = 3;
  uint8_t periodoSampleAndHoldTicks = 4;
};
struct ParametrosPrediccionCurvatura {
  float alphaPendiente = 0.05f;
  float limiteSaturacionKappa = 0.001f;
  float factorMaxDesvioRelativo = 2.0f;
};
enum class ConfianzaLinea : uint8_t { FUERTE, DEBIL, PERDIDA };
const uint8_t HISTORIAL_KAPPA_MAX = 8;
struct EstadoNucleo {
  float errorAnterior = 0.0f;
  float integral = 0.0f;
  float derivadaFiltrada = 0.0f;
  bool primerTick = true;
  float ultimaPosNormalizada = 0.0f;
  bool huboLineaAlgunaVez = false;
  uint32_t msSinLineaUsable = 0;
  float pwmIzqAnterior = 0.0f;
  float pwmDerAnterior = 0.0f;
  float kappaCrudaAnterior = 0.0f;
  float pendienteFiltradaKappa = 0.0f;
  float kappaFiltrada = 0.0f;
  float gananciaActual = 0.3f;
  float factorGobernadorActual = 1.0f;
  bool enModoCurvaCerrada = false;
  uint32_t msEnModoActual = 0;
  float historialDiferenciaPwm[HISTORIAL_KAPPA_MAX] = {0.0f};
  uint8_t historialDiferenciaPwmCount = 0;
  uint8_t historialDiferenciaPwmSiguiente = 0;
  uint8_t ticksDesdeUltimaMuestra = 0;
  float compensacionRetenida = 0.0f;
};
struct ComandoRuedas {
  float pwmIzquierda = 0.0f;
  float pwmDerecha = 0.0f;
  bool detenidoPorSeguridad = false;
};
enum HilType : uint8_t {
  HELLO = 0x01, CAPABILITIES = 0x02, CONFIG = 0x03, CONFIG_ACK = 0x04,
  START = 0x10, STOP = 0x11, ARM_MOTORS = 0x12, ARM_ACK = 0x13,
  SENSOR_FRAME = 0x20, ACTUATOR_FRAME = 0x21,
  PROFILE_REPORT = 0x30, LOG = 0x40, ERROR_FRAME = 0x7E, RESET = 0x7F
};
const size_t MAX_RAW_FRAME = 300;
class Writer {
 public:
  uint8_t data[MAX_RAW_FRAME]; size_t length = 0; bool ok = true;
  void u8(uint8_t v) { put(v); }
  void u32(uint32_t v) { for (uint8_t i = 0; i < 4; ++i) put((v >> (8 * i)) & 0xFF); }
  void f32(float v) { union { float f; uint8_t b[4]; } x; x.f = v; for (uint8_t i = 0; i < 4; ++i) put(x.b[i]); }
  void str(const char *s) { size_t n = strlen(s); if (n > 255) { ok = false; return; } u8((uint8_t)n); for (size_t i = 0; i < n; ++i) put((uint8_t)s[i]); }
 private:
  void put(uint8_t v) { if (length < MAX_RAW_FRAME) data[length++] = v; else ok = false; }
};
class Reader {
 public:
  const uint8_t *data; size_t length, offset = 0;
  Reader(const uint8_t *p, size_t n) : data(p), length(n) {}
  bool u8(uint8_t &v) { if (offset >= length) return false; v = data[offset++]; return true; }
  bool u32(uint32_t &v) { uint8_t b[4]; for (uint8_t i = 0; i < 4; i++) if (!u8(b[i])) return false; v = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24); return true; }
  bool f32(float &v) { union { float f; uint8_t b[4]; } x; for (uint8_t i = 0; i < 4; i++) if (!u8(x.b[i])) return false; v = x.f; return isfinite(v); }
  bool end() const { return offset == length; }
};
float calcularErrorYConfianza(const float *lecturas, float &confianza);
ConfianzaLinea clasificarConfianza(float confianza, const ControlProfile &cfg);
float avanzarSlew(float anterior, float objetivo, float dtSeconds, float maxPorSeg);
float estimarCurvaturaCausalPorPwm(float pwmIzqAnterior, float pwmDerAnterior, float pwmCruceroReferencia);
float predecirCurvaturaUnPaso(float kappaCruda, float kappaCrudaAnterior, float pendienteFiltradaAnterior, float dtSeconds, const ParametrosPrediccionCurvatura &params, float &pendienteFiltradaSalida, bool &usoFallback);
float calcularGananciaObjetivo(float kappaFiltradaAbs, const ParametrosGananciaAdaptativa &p);
float calcularFactorGobernadorObjetivo(float kappaFiltradaAbs, const ParametrosGobernadorVelocidad &p);
ComandoRuedas calcularNucleoControl(const float *lecturas, float dtSeconds, EstadoNucleo &estado, const ControlProfile &cfg);
void reiniciarEstadoNucleo(EstadoNucleo &estado);
void detenerMotores();
void aplicarPwmFisico(float pwmIzq, float pwmDer);
void leerSensoresReales(float *destino);
uint16_t calcularConfigHash();
uint16_t crc16(const uint8_t *bytes, size_t length);
size_t cobsEncode(const uint8_t *input, size_t length, uint8_t *output, size_t capacity);
bool cobsDecode(const uint8_t *input, size_t length, uint8_t *output, size_t &outLength);
void sendFrame(uint8_t type, const Writer &payload);
void sendError(const char *code, const char *message);
void sendConfigAck(bool ok, const char *message);
void sendArmAck(bool ok, bool armado, const char *message);
void sendCapabilities();
void processMessage(uint8_t type, const uint8_t *payload, size_t length);
void processEncodedFrame(const uint8_t *encoded, size_t length);
bool esCaracterComandoValido(uint8_t b);
void reinyectarCandidatoComoBinario();
void procesarEntradaSerial();
void imprimirAyuda();
void imprimirEstado();
void ejecutarCalibracion();
void ejecutarDump();
void ejecutarMedirCiclo();
void procesarComando(String cmd);
#define NUM_SENSORS 16
#define NUM_SAMPLES_PER_SENSOR 3
#define IN_PIN A1
const int PWMI = D5;
const int PWMD = D8;
const int DirI = D6;
const int DirD = D7;
const uint16_t Frecuencia = 5000;
const byte Resolucion = 10;
const byte Canales[] = {0, 1};
QTRSensorsMux qtra(
  (unsigned char[]){0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15},
  NUM_SENSORS, NUM_SAMPLES_PER_SENSOR, (unsigned char)IN_PIN,
  (unsigned char[]){D9, D10, D0, D2});
unsigned int sensorValuesCrudos[NUM_SENSORS];
const float POSICION_SENSOR_MM[NUM_SENSORS] = {
  -43.76f, -38.56f, -32.76f, -26.76f, -20.46f, -13.96f, -8.06f, -1.96f,
  4.04f, 9.84f, 15.44f, 20.84f, 26.64f, 32.04f, 37.34f, 42.64f,
};
const float DISTANCIA_AL_FRENTE_MM = 60.0f;
const float ANCHO_ENTRE_RUEDAS_MM = 160.0f;
#define CONTROL_PROFILE_ID "XIAO_LVRV_BASE_V30"
#define FIRMWARE_ARM_CAPABILITY_VERSION 1
ControlProfile perfil;
ParametrosGananciaAdaptativa paramsGanancia;
ParametrosGobernadorVelocidad paramsGobernador;
ParametrosDesacopleCicloLimite paramsDesacople;
ParametrosPrediccionCurvatura paramsPrediccion;
uint16_t calcularConfigHash() {
  char buf[400];
  snprintf(buf, sizeof(buf),
    "%s|kp=%.3f|ti=%.4f|td=%.3f|dz=%.3f|crucero=%.3f|minCurva=%.3f|decay=%.2f|autMax=%.2f|autRev=%.2f|thFuerte=%.2f|thMin=%.2f|slew=%.2f"
    "|ganBase=%.2f|ganMax=%.2f|kUmbBajo=%.4f|kUmbAlto=%.4f|gobFactorMin=%.2f|desUmbEntrada=%.4f|desUmbSalida=%.4f|predAlpha=%.3f"
    "|ns=%d|pwmRes=%d",
    CONTROL_PROFILE_ID, perfil.kp, perfil.ti, perfil.td, perfil.deadzoneNorm,
    perfil.pwmCrucero, perfil.pwmMinCurva, perfil.decaimientoCurva,
    perfil.autoridadMaxima, perfil.autoridadReversa, perfil.umbralLineaFuerte,
    perfil.umbralLineaMin, perfil.slewMaxPorSeg,
    paramsGanancia.gananciaBase, paramsGanancia.gananciaMaxima, paramsGanancia.kappaUmbralBajo, paramsGanancia.kappaUmbralAlto,
    paramsGobernador.factorMinimo, paramsDesacople.kappaUmbralEntrada, paramsDesacople.kappaUmbralSalida, paramsPrediccion.alphaPendiente,
    NUM_SENSORS, (1 << Resolucion) - 1);
  return crc16((const uint8_t *)buf, strlen(buf));
}
float calcularErrorYConfianza(const float *lecturas, float &confianza) {
  float pesos = 0.0f, valores = 0.0f, maxValor = 0.0f;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    float v = constrain(lecturas[i], 0.0f, 1.0f);
    pesos += v * POSICION_SENSOR_MM[i];
    valores += v;
    if (v > maxValor) maxValor = v;
  }
  confianza = maxValor;
  if (valores <= 0.0f) return 0.0f;
  const float semiAnchoArregloMm = 43.76f;
  return (pesos / valores) / semiAnchoArregloMm;
}
ConfianzaLinea clasificarConfianza(float confianza, const ControlProfile &cfg) {
  if (confianza < cfg.umbralLineaMin) return ConfianzaLinea::PERDIDA;
  if (confianza < cfg.umbralLineaFuerte) return ConfianzaLinea::DEBIL;
  return ConfianzaLinea::FUERTE;
}
float avanzarSlew(float anterior, float objetivo, float dtSeconds, float maxPorSeg) {
  float delta = objetivo - anterior;
  float maxDelta = maxPorSeg * dtSeconds;
  if (delta > maxDelta) delta = maxDelta;
  else if (delta < -maxDelta) delta = -maxDelta;
  return anterior + delta;
}
float estimarCurvaturaCausalPorPwm(float pwmIzqAnterior, float pwmDerAnterior, float pwmCruceroReferencia) {
  float referencia = max(pwmCruceroReferencia, 0.01f);
  return (pwmDerAnterior - pwmIzqAnterior) / (ANCHO_ENTRE_RUEDAS_MM * referencia);
}
float predecirCurvaturaUnPaso(float kappaCruda, float kappaCrudaAnterior, float pendienteFiltradaAnterior, float dtSeconds,
                               const ParametrosPrediccionCurvatura &params, float &pendienteFiltradaSalida, bool &usoFallback) {
  float pendienteCruda = (dtSeconds > 0.0f) ? (kappaCruda - kappaCrudaAnterior) / dtSeconds : 0.0f;
  pendienteFiltradaSalida = params.alphaPendiente * pendienteCruda + (1.0f - params.alphaPendiente) * pendienteFiltradaAnterior;
  float kappaPredicha = kappaCruda + pendienteFiltradaSalida * dtSeconds;
  float saturacion = fabsf(kappaCruda) + params.limiteSaturacionKappa;
  kappaPredicha = constrain(kappaPredicha, -saturacion, saturacion);
  bool invierteSignoSignificativo = fabsf(kappaCruda) > params.limiteSaturacionKappa &&
      ((kappaPredicha >= 0.0f) != (kappaCruda >= 0.0f));
  bool excedeDesvioRelativo = fabsf(kappaPredicha) > params.factorMaxDesvioRelativo * fabsf(kappaCruda) + params.limiteSaturacionKappa;
  usoFallback = invierteSignoSignificativo || excedeDesvioRelativo;
  if (usoFallback) kappaPredicha = kappaCruda;
  return kappaPredicha;
}
float calcularGananciaObjetivo(float kappaFiltradaAbs, const ParametrosGananciaAdaptativa &p) {
  if (p.kappaUmbralAlto <= p.kappaUmbralBajo) return p.gananciaBase;
  float t = constrain((kappaFiltradaAbs - p.kappaUmbralBajo) / (p.kappaUmbralAlto - p.kappaUmbralBajo), 0.0f, 1.0f);
  return p.gananciaBase + t * (p.gananciaMaxima - p.gananciaBase);
}
float calcularFactorGobernadorObjetivo(float kappaFiltradaAbs, const ParametrosGobernadorVelocidad &p) {
  if (p.kappaUmbralAlto <= p.kappaUmbralBajo) return 1.0f;
  float t = constrain((kappaFiltradaAbs - p.kappaUmbralBajo) / (p.kappaUmbralAlto - p.kappaUmbralBajo), 0.0f, 1.0f);
  return 1.0f - t * (1.0f - p.factorMinimo);
}
ComandoRuedas calcularNucleoControl(const float *lecturas, float dtSeconds, EstadoNucleo &estado, const ControlProfile &cfg) {
  if (!(dtSeconds > 0.0f) || dtSeconds > 0.5f) dtSeconds = 0.004f;
  float confianza = 0.0f;
  float posNorm = calcularErrorYConfianza(lecturas, confianza);
  ConfianzaLinea nivel = clasificarConfianza(confianza, cfg);
  ComandoRuedas salida;
  if (nivel == ConfianzaLinea::PERDIDA) {
    estado.msSinLineaUsable += (uint32_t)(dtSeconds * 1000.0f);
    posNorm = estado.huboLineaAlgunaVez ? estado.ultimaPosNormalizada : 0.0f;
    if (estado.msSinLineaUsable >= cfg.timeoutLineaPerdidaMs) {
      salida.pwmIzquierda = avanzarSlew(estado.pwmIzqAnterior, 0.0f, dtSeconds, cfg.slewMaxPorSeg);
      salida.pwmDerecha = avanzarSlew(estado.pwmDerAnterior, 0.0f, dtSeconds, cfg.slewMaxPorSeg);
      salida.detenidoPorSeguridad = true;
      estado.pwmIzqAnterior = salida.pwmIzquierda;
      estado.pwmDerAnterior = salida.pwmDerecha;
      estado.integral = 0.0f;
      return salida;
    }
  } else {
    estado.msSinLineaUsable = 0;
    estado.ultimaPosNormalizada = posNorm;
    estado.huboLineaAlgunaVez = true;
  }
  float kappaMedidaUnTick = estimarCurvaturaCausalPorPwm(estado.pwmIzqAnterior, estado.pwmDerAnterior, cfg.pwmCrucero);
  float pendienteFiltradaSalida = 0.0f;
  bool usoFallbackPrediccion = false;
  float kappaPredicha = predecirCurvaturaUnPaso(kappaMedidaUnTick, estado.kappaCrudaAnterior, estado.pendienteFiltradaKappa,
                                                 dtSeconds, paramsPrediccion, pendienteFiltradaSalida, usoFallbackPrediccion);
  estado.kappaCrudaAnterior = kappaMedidaUnTick;
  estado.pendienteFiltradaKappa = pendienteFiltradaSalida;
  estado.kappaFiltrada = paramsGanancia.alphaFiltroKappa * kappaMedidaUnTick + (1.0f - paramsGanancia.alphaFiltroKappa) * estado.kappaFiltrada;
  float gananciaObjetivo = calcularGananciaObjetivo(fabsf(estado.kappaFiltrada), paramsGanancia);
  estado.gananciaActual = avanzarSlew(estado.gananciaActual, gananciaObjetivo, dtSeconds, paramsGanancia.slewMaxGananciaPorSeg);
  float factorGobernadorObjetivo = calcularFactorGobernadorObjetivo(fabsf(estado.kappaFiltrada), paramsGobernador);
  estado.factorGobernadorActual = avanzarSlew(estado.factorGobernadorActual, factorGobernadorObjetivo, dtSeconds, paramsGobernador.slewMaxFactorPorSeg);
  estado.historialDiferenciaPwm[estado.historialDiferenciaPwmSiguiente] = estado.pwmDerAnterior - estado.pwmIzqAnterior;
  estado.historialDiferenciaPwmSiguiente = (estado.historialDiferenciaPwmSiguiente + 1) % paramsDesacople.ticksPromedioKappa;
  if (estado.historialDiferenciaPwmCount < paramsDesacople.ticksPromedioKappa) estado.historialDiferenciaPwmCount++;
  float kappaAbs = fabsf(estado.kappaFiltrada);
  if (!estado.enModoCurvaCerrada && kappaAbs > paramsDesacople.kappaUmbralEntrada) {
    estado.enModoCurvaCerrada = true;
    estado.msEnModoActual = 0;
  } else if (estado.enModoCurvaCerrada) {
    estado.msEnModoActual += (uint32_t)(dtSeconds * 1000.0f);
    if (estado.msEnModoActual >= paramsDesacople.tiempoMinimoEnModoMs && kappaAbs < paramsDesacople.kappaUmbralSalida) {
      estado.enModoCurvaCerrada = false;
    }
  }
  float compensacionNormalizada;
  const float semiAnchoArregloMm = 43.76f;
  if (estado.enModoCurvaCerrada) {
    float referencia = max(cfg.pwmCrucero, 0.01f);
    float sumaDiferencia = 0.0f;
    for (uint8_t i = 0; i < estado.historialDiferenciaPwmCount; i++) sumaDiferencia += estado.historialDiferenciaPwm[i];
    float kappaMedidaPromediada = (sumaDiferencia / estado.historialDiferenciaPwmCount) / (ANCHO_ENTRE_RUEDAS_MM * referencia);
    if (estado.ticksDesdeUltimaMuestra == 0) {
      float sesgoPredichoMm = (DISTANCIA_AL_FRENTE_MM * DISTANCIA_AL_FRENTE_MM * kappaMedidaPromediada) / 2.0f;
      estado.compensacionRetenida = (estado.gananciaActual * sesgoPredichoMm) / semiAnchoArregloMm;
    }
    estado.ticksDesdeUltimaMuestra = (estado.ticksDesdeUltimaMuestra + 1) % paramsDesacople.periodoSampleAndHoldTicks;
    compensacionNormalizada = estado.compensacionRetenida;
  } else {
    estado.ticksDesdeUltimaMuestra = 0;
    float sesgoPredichoMm = (DISTANCIA_AL_FRENTE_MM * DISTANCIA_AL_FRENTE_MM * kappaPredicha) / 2.0f;
    compensacionNormalizada = (estado.gananciaActual * sesgoPredichoMm) / semiAnchoArregloMm;
  }
  float error = -posNorm + compensacionNormalizada;
  if (fabsf(error) < cfg.deadzoneNorm) error = 0.0f;
  float derivadaCruda = estado.primerTick ? 0.0f : (error - estado.errorAnterior) / dtSeconds;
  estado.primerTick = false;
  estado.derivadaFiltrada = cfg.kdFilterAlpha * derivadaCruda + (1.0f - cfg.kdFilterAlpha) * estado.derivadaFiltrada;
  estado.integral += (error * dtSeconds) + (dtSeconds * (error - estado.errorAnterior)) / 2.0f;
  estado.integral = constrain(estado.integral, -cfg.integralClampAbs, cfg.integralClampAbs);
  if (error * estado.integral < 0.0f) estado.integral = 0.0f;
  float correccion = cfg.kp * (error + cfg.ti * estado.integral + cfg.td * estado.derivadaFiltrada);
  estado.errorAnterior = error;
  float factorConfianza = (nivel == ConfianzaLinea::FUERTE) ? 1.0f : 0.6f;
  float pwmCruceroEfectivoBase = factorConfianza *
      (cfg.pwmMinCurva + (cfg.pwmCrucero - cfg.pwmMinCurva) * expf(-cfg.decaimientoCurva * fabsf(error)));
  float pwmCruceroEfectivo = pwmCruceroEfectivoBase * estado.factorGobernadorActual;
  float vIzqObjetivo = pwmCruceroEfectivo + correccion;
  float vDerObjetivo = pwmCruceroEfectivo - correccion;
  float techoIzq = (vIzqObjetivo >= 0.0f) ? cfg.autoridadMaxima : cfg.autoridadReversa;
  float techoDer = (vDerObjetivo >= 0.0f) ? cfg.autoridadMaxima : cfg.autoridadReversa;
  vIzqObjetivo = constrain(vIzqObjetivo, -techoIzq, techoIzq);
  vDerObjetivo = constrain(vDerObjetivo, -techoDer, techoDer);
  salida.pwmIzquierda = avanzarSlew(estado.pwmIzqAnterior, vIzqObjetivo, dtSeconds, cfg.slewMaxPorSeg);
  salida.pwmDerecha = avanzarSlew(estado.pwmDerAnterior, vDerObjetivo, dtSeconds, cfg.slewMaxPorSeg);
  estado.pwmIzqAnterior = salida.pwmIzquierda;
  estado.pwmDerAnterior = salida.pwmDerecha;
  return salida;
}
void reiniciarEstadoNucleo(EstadoNucleo &estado) {
  estado = EstadoNucleo();
  estado.gananciaActual = paramsGanancia.gananciaBase;
}
bool calibracionValida = false;
void detenerMotores() {
  ledcWrite(Canales[0], 0);
  ledcWrite(Canales[1], 0);
  digitalWrite(DirD, LOW);
  digitalWrite(DirI, LOW);
}
void aplicarPwmFisico(float pwmIzq, float pwmDer) {
  int pasos1023 = (1 << Resolucion) - 1;
  int magIzq = (int)(constrain(fabsf(pwmIzq), 0.0f, 1.0f) * pasos1023);
  int magDer = (int)(constrain(fabsf(pwmDer), 0.0f, 1.0f) * pasos1023);
  digitalWrite(DirI, pwmIzq >= 0.0f ? HIGH : LOW);
  digitalWrite(DirD, pwmDer >= 0.0f ? HIGH : LOW);
  ledcWrite(Canales[1], magIzq);
  ledcWrite(Canales[0], magDer);
}
void leerSensoresReales(float *destino) {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    destino[i] = constrain((float)sensorValuesCrudos[i] / 1000.0f, 0.0f, 1.0f);
  }
}
EstadoNucleo estadoFisico;
bool fisicoActivo = false;
unsigned long ultimoCicloFisicoUs = 0;
bool primerCicloFisico = true;
bool motoresFisicosArmados = false;
#define HIL_ARM_CONFIRMATION_CODE 0x41524D31UL
const uint32_t HIL_TIMEOUT_MS = 500;
const uint8_t NUM_PWM_HIL = 2;
const uint8_t PROTOCOL_VERSION = 1;
uint8_t serialFrame[MAX_RAW_FRAME];
size_t serialFrameLength = 0;
#define MAX_CANDIDATO_COMANDO 32
uint8_t bufferCandidatoBytes[MAX_CANDIDATO_COMANDO];
size_t bufferCandidatoLength = 0;
bool hilHandshake = false, hilConfigured = false, hilRunning = false;
unsigned long ultimoFrameHilMs = 0;
float sensoresHil[NUM_SENSORS] = {0};
float configuredDtSeconds = 0.004f;
EstadoNucleo estadoHil;
uint16_t crc16(const uint8_t *bytes, size_t length) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < length; ++i) {
    crc ^= (uint16_t)bytes[i] << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}
size_t cobsEncode(const uint8_t *input, size_t length, uint8_t *output, size_t capacity) {
  if (capacity == 0) return 0;
  size_t read = 0, write = 1, codeIndex = 0; uint8_t code = 1;
  while (read < length) {
    if (input[read] == 0) { if (codeIndex >= capacity) return 0; output[codeIndex] = code; code = 1; codeIndex = write++; if (write > capacity) return 0; ++read; }
    else { if (write >= capacity) return 0; output[write++] = input[read++]; if (++code == 0xFF) { output[codeIndex] = code; code = 1; codeIndex = write++; if (write > capacity) return 0; } }
  }
  if (codeIndex >= capacity) return 0; output[codeIndex] = code;
  return write;
}
bool cobsDecode(const uint8_t *input, size_t length, uint8_t *output, size_t &outLength) {
  size_t read = 0, write = 0; outLength = 0;
  while (read < length) {
    uint8_t code = input[read++]; if (code == 0) return false;
    for (uint8_t i = 1; i < code; ++i) { if (read >= length || write >= MAX_RAW_FRAME) return false; output[write++] = input[read++]; }
    if (code < 0xFF && read < length) { if (write >= MAX_RAW_FRAME) return false; output[write++] = 0; }
  }
  outLength = write; return true;
}
void sendFrame(uint8_t type, const Writer &payload) {
  if (!payload.ok || payload.length > 0xFFFF) return;
  uint8_t raw[MAX_RAW_FRAME], encoded[MAX_RAW_FRAME + 2];
  size_t n = 0;
  raw[n++] = PROTOCOL_VERSION; raw[n++] = type;
  raw[n++] = payload.length & 0xFF; raw[n++] = payload.length >> 8;
  memcpy(raw + n, payload.data, payload.length); n += payload.length;
  uint16_t crc = crc16(raw, n); raw[n++] = crc & 0xFF; raw[n++] = crc >> 8;
  size_t enc = cobsEncode(raw, n, encoded, sizeof(encoded));
  if (enc) { Serial.write(encoded, enc); Serial.write((uint8_t)0x00); }
}
void sendError(const char *code, const char *message) { Writer p; p.str(code); p.str(message); sendFrame(ERROR_FRAME, p); }
void sendConfigAck(bool ok, const char *message) { Writer p; p.u8(ok ? 1 : 0); p.str(message); sendFrame(CONFIG_ACK, p); }
void sendArmAck(bool ok, bool armado, const char *message) {
  Writer p; p.u8(ok ? 1 : 0); p.u8(armado ? 1 : 0); p.str(message); sendFrame(ARM_ACK, p);
}
void sendCapabilities() {
  char plataforma[96];
  snprintf(plataforma, sizeof(plataforma), "XIAO ESP32-S3|perfil=%s|hash=%04X|armCap=%d", CONTROL_PROFILE_ID, calcularConfigHash(), FIRMWARE_ARM_CAPABILITY_VERSION);
  Writer p; p.u8(PROTOCOL_VERSION); p.str(plataforma); p.u8(NUM_SENSORS); p.u8(NUM_PWM_HIL); p.f32(-1.0f); p.f32(1.0f);
  sendFrame(CAPABILITIES, p);
}
void processMessage(uint8_t type, const uint8_t *payload, size_t length) {
  Reader r(payload, length);
  if (type == HELLO) {
    uint8_t requested; if (!r.u8(requested) || !r.end()) { sendError("INVALID_MESSAGE", "HELLO payload invalid"); return; }
    if (requested != PROTOCOL_VERSION) { sendError("UNSUPPORTED_VERSION", "Only protocol version 1 is supported"); return; }
    detenerMotores(); motoresFisicosArmados = false;
    hilHandshake = true; hilConfigured = false; hilRunning = false; reiniciarEstadoNucleo(estadoHil); sendCapabilities(); return;
  }
  if (!hilHandshake) { sendError("HANDSHAKE_REQUIRED", "Send HELLO before this message"); return; }
  if (type == CONFIG) {
    float dt, scale; uint8_t n;
    if (!r.f32(dt) || !r.u8(n) || !r.f32(scale) || !r.end() || dt <= 0 || scale <= 0) { sendConfigAck(false, "Invalid CONFIG"); return; }
    if (n != NUM_SENSORS) { sendConfigAck(false, "This firmware requires 16 sensors"); return; }
    configuredDtSeconds = dt;
    hilConfigured = true; hilRunning = false; reiniciarEstadoNucleo(estadoHil); ultimoFrameHilMs = millis(); sendConfigAck(true, ""); return;
  }
  if (type == ARM_MOTORS) {
    uint8_t armarByte; uint32_t codigo;
    if (!r.u8(armarByte) || !r.u32(codigo) || !r.end()) { sendError("INVALID_MESSAGE", "ARM_MOTORS payload invalid"); return; }
    bool armar = armarByte != 0;
    if (!armar) {
      motoresFisicosArmados = false;
      detenerMotores();
      sendArmAck(true, false, "");
      return;
    }
    if (fisicoActivo) {
      sendArmAck(false, false, "Modo fisico standalone activo -- DETENER primero.");
      return;
    }
    if (codigo != HIL_ARM_CONFIRMATION_CODE) {
      motoresFisicosArmados = false;
      sendArmAck(false, false, "Codigo de confirmacion invalido -- armado rechazado.");
      return;
    }
    motoresFisicosArmados = true;
    sendArmAck(true, true, "");
    return;
  }
  if (type == START) {
    if (!r.end()) { sendError("INVALID_MESSAGE", "START must have empty payload"); return; }
    if (!hilConfigured) { sendError("CONFIG_REQUIRED", "Configure before START"); return; }
    fisicoActivo = false;
    detenerMotores(); hilRunning = true; ultimoFrameHilMs = millis(); reiniciarEstadoNucleo(estadoHil); return;
  }
  if (type == STOP || type == RESET) {
    if (!r.end()) { sendError("INVALID_MESSAGE", "Control message must have empty payload"); return; }
    hilRunning = false; motoresFisicosArmados = false; detenerMotores(); reiniciarEstadoNucleo(estadoHil); if (type == RESET) hilConfigured = false; return;
  }
  if (type == SENSOR_FRAME) {
    uint32_t tick; float dt; uint8_t count;
    if (!r.u32(tick) || !r.f32(dt) || !r.u8(count) || count != NUM_SENSORS || dt <= 0) { sendError("INVALID_SENSOR_FRAME", "Expected 16 finite readings"); return; }
    for (uint8_t i = 0; i < NUM_SENSORS; ++i) if (!r.f32(sensoresHil[i])) { sendError("INVALID_SENSOR_FRAME", "Truncated readings"); return; }
    if (!r.end()) { sendError("INVALID_SENSOR_FRAME", "Unexpected payload bytes"); return; }
    if (!hilRunning) { sendError("NOT_RUNNING", "START required before SENSOR_FRAME"); return; }
    ultimoFrameHilMs = millis();
    unsigned long t0 = micros();
    ComandoRuedas cmd = calcularNucleoControl(sensoresHil, dt, estadoHil, perfil);
    uint32_t tAlgoritmo = micros() - t0;
    if (motoresFisicosArmados) aplicarPwmFisico(cmd.pwmIzquierda, cmd.pwmDerecha);
    else detenerMotores();
    Writer out;
    out.u32(tick); out.f32(cmd.pwmIzquierda); out.f32(cmd.pwmDerecha); out.u8(1); out.u32(tAlgoritmo);
    out.u32(0); out.u32(0);
    sendFrame(ACTUATOR_FRAME, out); return;
  }
  sendError("UNEXPECTED_MESSAGE", "Message type not accepted from LVRV");
}
void processEncodedFrame(const uint8_t *encoded, size_t length) {
  uint8_t raw[MAX_RAW_FRAME]; size_t rawLength;
  if (!cobsDecode(encoded, length, raw, rawLength) || rawLength < 6) { sendError("MALFORMED_FRAME", "Invalid COBS frame"); return; }
  uint16_t received = (uint16_t)raw[rawLength - 2] | ((uint16_t)raw[rawLength - 1] << 8);
  if (crc16(raw, rawLength - 2) != received) { sendError("CRC_MISMATCH", "CRC-16 validation failed"); return; }
  if (raw[0] != PROTOCOL_VERSION) { sendError("UNSUPPORTED_VERSION", "Frame version is not supported"); return; }
  uint16_t declared = (uint16_t)raw[2] | ((uint16_t)raw[3] << 8);
  if (declared != rawLength - 6) { sendError("MALFORMED_FRAME", "LEN does not match payload"); return; }
  processMessage(raw[1], raw + 4, declared);
}
bool esCaracterComandoValido(uint8_t b) { return (b >= 'A' && b <= 'Z') || b == '_'; }
void reinyectarCandidatoComoBinario() {
  for (size_t i = 0; i < bufferCandidatoLength; i++) {
    if (serialFrameLength < sizeof(serialFrame)) {
      serialFrame[serialFrameLength++] = bufferCandidatoBytes[i];
    } else {
      serialFrameLength = 0;
      sendError("MALFORMED_FRAME", "Frame exceeds buffer");
    }
  }
  bufferCandidatoLength = 0;
}
void procesarEntradaSerial() {
  while (Serial.available()) {
    int incoming = Serial.read();
    if (incoming < 0) break;
    uint8_t b = (uint8_t)incoming;
    if (bufferCandidatoLength > 0) {
      if (b == '\n' || b == '\r') {
        String cmd;
        for (size_t i = 1; i < bufferCandidatoLength; i++) cmd += (char)bufferCandidatoBytes[i];
        bufferCandidatoLength = 0;
        procesarComando(cmd);
        continue;
      }
      if (esCaracterComandoValido(b) && bufferCandidatoLength < MAX_CANDIDATO_COMANDO) {
        bufferCandidatoBytes[bufferCandidatoLength++] = b;
        continue;
      }
      reinyectarCandidatoComoBinario();
    }
    if (b == 0x00) {
      if (serialFrameLength) processEncodedFrame(serialFrame, serialFrameLength);
      serialFrameLength = 0;
      continue;
    }
    if (b == '!' && serialFrameLength == 0) {
      bufferCandidatoBytes[0] = b;
      bufferCandidatoLength = 1;
      continue;
    }
    if (serialFrameLength < sizeof(serialFrame)) {
      serialFrame[serialFrameLength++] = b;
    } else {
      serialFrameLength = 0;
      sendError("MALFORMED_FRAME", "Frame exceeds buffer");
    }
  }
}
void imprimirAyuda() {
  Serial.println(F("=== XIAO — demo HIL con motores fisicos (Paquete B, slot PD adaptativo) — comandos ==="));
  Serial.println(F("Todo comando debe empezar con '!':"));
  Serial.println(F("!AYUDA           - este mensaje"));
  Serial.println(F("!ESTADO          - perfil activo, hash, calibracion, modo actual, armado HIL"));
  Serial.println(F("!CALIBRAR        - calibracion guiada (~5s)"));
  Serial.println(F("!DUMP            - 16 lecturas calibradas [0,1]"));
  Serial.println(F("!MEDIR_CICLO     - periodo real de lectura+control, sin motores"));
  Serial.println(F("!ACTIVAR_FISICO  - activa el modo fisico standalone (excluyente con HIL armado)"));
  Serial.println(F("!DETENER         - para motores y desactiva el modo fisico"));
  Serial.println(F("NOTA: el armado/desarmado de motores fisicos en modo HIL (ARM_MOTORS/ARM_ACK)"));
  Serial.println(F("solo se controla por el protocolo binario HIL, desde la app -- no hay comando Serial para armar."));
}
void imprimirEstado() {
  Serial.print(F("Perfil: ")); Serial.print(CONTROL_PROFILE_ID);
  Serial.print(F(" hash=")); Serial.println(calcularConfigHash(), HEX);
  Serial.print(F("Calibracion valida: ")); Serial.println(calibracionValida ? "SI" : "NO");
  Serial.print(F("Modo fisico activo: ")); Serial.println(fisicoActivo ? "SI" : "NO");
  Serial.print(F("Modo HIL activo: ")); Serial.println(hilRunning ? "SI" : "NO");
  Serial.print(F("Motores fisicos ARMADOS (HIL): ")); Serial.println(motoresFisicosArmados ? "SI" : "NO");
}
void ejecutarCalibracion() {
  Serial.println(F("Calibrando (~5s) — mueve la regleta sobre linea y fondo..."));
  unsigned long inicio = millis();
  while (millis() - inicio < 5000) {
    qtra.calibrate();
  }
  calibracionValida = true;
  Serial.println(F("Calibracion completa."));
}
void ejecutarDump() {
  if (!calibracionValida) Serial.println(F("AVISO: sin CALIBRAR previo — valores no representativos."));
  qtra.readLine(sensorValuesCrudos);
  float lecturas[NUM_SENSORS];
  leerSensoresReales(lecturas);
  Serial.print(F("DIAG"));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { Serial.print(','); Serial.print(lecturas[i], 4); }
  Serial.println();
}
void ejecutarMedirCiclo() {
  const int N = 200;
  float lecturas[NUM_SENSORS];
  EstadoNucleo estadoTmp;
  unsigned long minUs = 0xFFFFFFFF, maxUs = 0, sumaUs = 0;
  for (int i = 0; i < N; i++) {
    unsigned long t0 = micros();
    qtra.readLine(sensorValuesCrudos);
    leerSensoresReales(lecturas);
    ComandoRuedas cmd = calcularNucleoControl(lecturas, 0.004f, estadoTmp, perfil);
    (void)cmd;
    unsigned long dt = micros() - t0;
    if (dt < minUs) minUs = dt;
    if (dt > maxUs) maxUs = dt;
    sumaUs += dt;
  }
  Serial.print(F("MEDIR_CICLO,n=")); Serial.print(N);
  Serial.print(F(",min_us=")); Serial.print(minUs);
  Serial.print(F(",max_us=")); Serial.print(maxUs);
  Serial.print(F(",media_us=")); Serial.println((float)sumaUs / N, 1);
}
void procesarComando(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  if (cmd == "AYUDA") imprimirAyuda();
  else if (cmd == "ESTADO") imprimirEstado();
  else if (cmd == "CALIBRAR") ejecutarCalibracion();
  else if (cmd == "DUMP") ejecutarDump();
  else if (cmd == "MEDIR_CICLO") ejecutarMedirCiclo();
  else if (cmd == "ACTIVAR_FISICO") {
    if (hilRunning) { Serial.println(F("RECHAZADO: HIL esta activo — DETENER o esperar STOP primero.")); return; }
    if (motoresFisicosArmados) { Serial.println(F("RECHAZADO: motores armados en modo HIL — DESARMAR desde la app primero.")); return; }
    if (!calibracionValida) { Serial.println(F("RECHAZADO: ejecuta CALIBRAR primero.")); return; }
    fisicoActivo = true; primerCicloFisico = true; reiniciarEstadoNucleo(estadoFisico);
    Serial.println(F("Modo fisico ACTIVADO."));
  } else if (cmd == "DETENER") {
    fisicoActivo = false; hilRunning = false; motoresFisicosArmados = false; detenerMotores();
    Serial.println(F("Motores detenidos, modos desactivados."));
  } else {
    Serial.println(F("Comando no reconocido. Escribe !AYUDA."));
  }
}
void setup() {
  Serial.begin(115200);
  pinMode(DirI, OUTPUT); pinMode(DirD, OUTPUT);
  ledcSetup(Canales[0], Frecuencia, Resolucion);
  ledcSetup(Canales[1], Frecuencia, Resolucion);
  ledcAttachPin(PWMD, Canales[0]);
  ledcAttachPin(PWMI, Canales[1]);
  detenerMotores();
  calibracionValida = false;
  fisicoActivo = false;
  motoresFisicosArmados = false;
  Serial.println(F("XIAO — demo HIL con motores fisicos (Paquete B, slot PD adaptativo) — listo. Escribe !AYUDA."));
}
void loop() {
  procesarEntradaSerial();
  if (hilRunning && millis() - ultimoFrameHilMs > HIL_TIMEOUT_MS) {
    hilRunning = false; motoresFisicosArmados = false; detenerMotores(); reiniciarEstadoNucleo(estadoHil);
    sendError("TIMEOUT", "No SENSOR_FRAME received within 500 ms");
  }
  if (fisicoActivo && !hilRunning) {
    unsigned long ahoraUs = micros();
    float dtSeconds = primerCicloFisico ? configuredDtSeconds : (float)(ahoraUs - ultimoCicloFisicoUs) / 1000000.0f;
    ultimoCicloFisicoUs = ahoraUs;
    primerCicloFisico = false;
    qtra.readLine(sensorValuesCrudos);
    float lecturas[NUM_SENSORS];
    leerSensoresReales(lecturas);
    ComandoRuedas cmd = calcularNucleoControl(lecturas, dtSeconds, estadoFisico, perfil);
    aplicarPwmFisico(cmd.pwmIzquierda, cmd.pwmDerecha);
  }
}
