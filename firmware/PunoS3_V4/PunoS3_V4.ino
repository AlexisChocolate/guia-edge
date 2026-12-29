/*
  PUNO · Guía interactiva V4    |    ESP32-S3 N16R8
  Abre PunoS3_V4.ino en Arduino IDE. Usa la placa ESP32S3 Dev Module y
  VL53L1X de Pololu. El paquete esp32 de Espressif incluye el resto.
  Uso local sin Internet. Red Puno-S3, clave en clave.h, http://192.168.4.1/
  En cada arranque se recuperan los ajustes definidos aquí. El primer navegador
  sincroniza la hora. Se usa UTC-5 (Puno) y se identifica cada arranque en el CSV.

  IMPORTANTE. Esta versión sí activa la tira. Verifica primero el consumo
  total a plena carga y el límite de la fuente. 12 V solo para la etapa de
  potencia y la entrada del reductor. Nunca alimentar 5VIN y USB a la vez.
  MOSFET activo en alto, PWM en GPIO 14. No conectar la tira a un GPIO.
  MP3-TF-16P con microSD propia. Archivos /mp3/0001.mp3, 0002.mp3, 0003.mp3
  y 0004.mp3 (español, inglés, quechua reservada, bienvenida). UART a 9600 baudios.
  La tarjeta del lector HW-125 es distinta y se usa para /PUNO_V4.CSV.
  3 botones normalmente abiertos entre sus respectivos GPIO y GND.
  Monitor serie a 115200 baudios. No se espera a que se conecte un celular.

  Referencias de implementación
  https://github.com/pololu/vl53l1x-arduino
  https://github.com/DFRobot/DFRobotDFPlayerMini
  https://docs.espressif.com/projects/arduino-esp32/en/latest/api/ledc.html
*/
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <WiFi.h>
#include <WebServer.h>
#include <VL53L1X.h>
#if __has_include("clave.h")
#include "clave.h"
#else
#include "clave.example.h"
#endif
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_arduino_version.h>
#if ESP_ARDUINO_VERSION_MAJOR >= 3
#include <esp_random.h>
#endif
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <atomic>
#include <time.h>
#include <stdarg.h>

constexpr int PIN_TIRA = 14, PIN_LUZ = 1, PIN_DIVISOR = 7;
constexpr int BOTONES[3] = {4, 5, 6};   // ES, EN, OFF
constexpr int SDA_TOF = 8, SCL_TOF = 9;
constexpr int SD_CS_PIN = 10, SD_MOSI_PIN = 11, SD_SCK_PIN = 12, SD_MISO_PIN = 13;
constexpr int RX_AUDIO = 16, TX_AUDIO = 17;
constexpr char RED_LOCAL[] = "Puno-S3";
constexpr char RUTA_CSV[] = "/PUNO_V4.CSV";
constexpr uint32_t FRECUENCIA_PWM = 500;
constexpr uint32_t FILTRO_SALIDA_MS = 250;
constexpr uint32_t PAUSA_ORDEN_MS = 150;
constexpr int RESERVA_LUZ = 60;
constexpr int N_DATOS = 16;
constexpr int N_HIST = 12;
constexpr int VOLUMEN_INICIAL = 15;
constexpr bool INTERRUMPIR_SALUDO = true;
extern const char PAGINA[];
WebServer panel(80);
VL53L1X laser;

// Cada valor se valida también en el ESP32 antes de modificar la configuración.
struct Ajustes {
  int cm = 100, espera = 3000, salida = 5000, pausa = 500, rampa = 1500;
  int brillo[5] = {100,80,60,40,20};
  int cortes[4] = {820,1640,2460,3280};
  bool invertir = false, respaldo = false;
};
Ajustes cfg;
struct Peticion { uint32_t id, marca; int tipo; int arg[N_DATOS]; };
struct Resultado { uint32_t id; int codigo; const char *texto; };
struct Linea { char datos[256]; };
enum Accion { RELOJ=1, MODO, MANUAL_LED, VOLUMEN_MP3, PISTA, PARAR, CONSULTA, REINICIO_TOF, AJUSTES, MUESTRA, REINTENTAR_SD };
enum Fase { LIBRE, CONFIRMANDO, VISITA, ESPERANDO_SALIDA };
Fase fase = LIBRE;
struct Instantanea { uint32_t publicada; char json[3072]; };
QueueHandle_t solicitudes=nullptr, respuestas=nullptr, estados=nullptr, filas=nullptr;
SemaphoreHandle_t accesoSD=nullptr;
std::atomic<bool> sdOK(false), remontar(false), redOK(false);
std::atomic<uint32_t> escritas(0), fallosSD(0);
std::atomic<int> clientes(0);
bool bajaTension=false, controlOK=false, tareaSD=false;
uint32_t arranque=0, tRed=0, secuencia=0;
bool manual=false, falloDistancia=false, botonesPermitidos=false;
bool bruto[3]={}, pulsado[3]={};
uint32_t inicioCambio[3]={}, pulsaciones[3]={};
int distancia=-1, codigoToF=-1, luz=-1, luzFiltrada=-1, nivelLuz=2;
const char *estadoToF="Sin iniciar";
uint32_t tADC=0, tCandidato=0, tAusente=0, tFallo=0;
bool perdiendo=false, vigilanciaFallo=false, pwmOK=false, falloADC=false;
int brilloManual=0, brilloObjetivo=0, brilloActual=0, inicioBrillo=0;
uint32_t tRampa=0, tPWM=0;
int dutyAnterior=-1;
uint64_t msLED=0, msPresencia=0, inicioVisita=0, inicioAusencia=0;
uint64_t tiempoPrevio=0;
uint32_t visitas=0, completadas=0, ultimas[N_HIST]={};
uint32_t pedidos[4]={}, confirmados[4]={}, pruebas[4]={}, descartadas=0;
int volumen=VOLUMEN_INICIAL, volumenLeido=-1, pistas=-1, errorMp3=-1;
int pista=0, eventoAudio=0, estadoMP3=-1, errorConsulta=-1;
uint32_t tAudio=0, tOrden=0, tTx=0, tRx=0, tConsulta=0, tEstado=0;
uint8_t faseAudio=0, pregunta=0, consultas=0, sinRespuesta=0;
bool respondeMp3=false, conteoRealizado=false, enviarVolumen=false;
bool pistaManual=false, pistaRespaldo=false;
int64_t baseReloj=0;
const char *const IDIOMAS[]={"-","ES","EN","QU","BIENVENIDA"};

uint64_t desdeInicio() {
  return uint64_t(esp_timer_get_time())/1000ULL;
}

uint32_t unixAhora() {
  return baseReloj ? uint32_t((baseReloj + int64_t(desdeInicio())) / 1000LL) : 0;
}

void horaLocal(char *destino, size_t tam) {
  if (!baseReloj) {snprintf(destino,tam,"SIN_HORA"); return;}
  time_t local = time_t(unixAhora()) - 5*3600;
  struct tm t;
  gmtime_r(&local,&t);
  strftime(destino,tam,"%Y-%m-%dT%H:%M:%S-05:00",&t);
}

// Registro por eventos. No escribe en la tarjeta del MP3 ni formatea la de métricas.
constexpr char CABECERA[] =
 "arranque,ms,fecha_lima,modo,evento,visita,pista,distancia_mm,adc_luz,brillo_pct,volumen,duracion_ms,led_ms,estado_tof,error_mp3,descartadas\r\n";

bool registrar(const char *evento, int audio, uint64_t duracion) {
  if(!tareaSD)return false;
  Linea l = {};
  char fecha[32];horaLocal(fecha,sizeof(fecha));
  const uint32_t idVisita = (fase==VISITA || fase==ESPERANDO_SALIDA) ? visitas : 0;
  const int n=snprintf(l.datos,sizeof(l.datos),
    "%08lX,%llu,%s,%s,%s,%lu,%s,%d,%d,%d,%d,%llu,%llu,%d,%d,%lu\r\n",
    (unsigned long)arranque,(unsigned long long)desdeInicio(),fecha,manual?"MANUAL":"AUTO",
    evento,(unsigned long)idVisita,IDIOMAS[(audio>=1 && audio<=4)?audio:0],
    distancia,luzFiltrada,brilloActual,volumen,(unsigned long long)duracion,
    (unsigned long long)msLED,codigoToF,errorMp3,(unsigned long)descartadas);
  if(n<=0 || n>=int(sizeof(l.datos)) || !filas || xQueueSend(filas,&l,0)!=pdTRUE) {
    ++descartadas;return false;
  }
  return true;
}

bool escribirFila(const char *linea) {
  File f=SD.open(RUTA_CSV,FILE_APPEND);
  if(!f)return false;
  bool ok=true;
  if(!f.size())ok=f.write((const uint8_t*)CABECERA,strlen(CABECERA))==strlen(CABECERA);
  if(ok)ok=f.write((const uint8_t*)linea,strlen(linea))==strlen(linea);
  f.close();
  return ok;
}

// Solo esta tarea monta y escribe en SD. La descarga toma el mismo mutex.
// La cola permite seguir atendiendo al visitante si falla o falta la tarjeta.
void tareaDisco(void *) {
  bool inicial=true;
  uint32_t intento=0;
  pinMode(SD_CS_PIN,OUTPUT);
  digitalWrite(SD_CS_PIN,HIGH);
  SPI.begin(SD_SCK_PIN,SD_MISO_PIN,SD_MOSI_PIN,SD_CS_PIN);
  for(;;) {
    const bool forzar=remontar.exchange(false);
    if(inicial || forzar || (!sdOK.load() && millis()-intento>=30000)) {
      xSemaphoreTake(accesoSD,portMAX_DELAY);
      if(!inicial) SD.end();
      inicial=false;
      const bool ok=SD.begin(SD_CS_PIN,SPI,1000000,"/sd",5,false);
      sdOK.store(ok);
      if(!ok)++fallosSD;
      intento=millis();
      xSemaphoreGive(accesoSD);
    }
    Linea l;
    if(!sdOK.load()) {vTaskDelay(pdMS_TO_TICKS(200));continue;}
    if(xQueuePeek(filas,&l,pdMS_TO_TICKS(200))!=pdTRUE)continue;
    xSemaphoreTake(accesoSD,portMAX_DELAY);
    const bool ok=escribirFila(l.datos);
    if(ok) {xQueueReceive(filas,&l,0);++escritas;}
    else {sdOK.store(false);++fallosSD;intento=millis();}
    xSemaphoreGive(accesoSD);
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}


// Esta tarea es la única que maneja Wire y el láser. Los reintentos de I2C
// se ejecutan aparte para que no bloqueen el botón, el MP3 ni el servidor.
constexpr uint32_t ESPERA_MEDIDA_MS = 1500, REINTENTO_TOF_MS = 4000;
constexpr uint8_t DIRECCION_TOF = 0x29;
struct InformeToF {
  int mm = -1, codigo = -1, i2c = -1;
  const char *texto = "Iniciando sensor";
  uint32_t muestras = 0, ultima = 0, intentos = 0, actividad = 0;
  bool espera = false;
};
InformeToF medicion, publicado, actual;
portMUX_TYPE cerrojoToF = portMUX_INITIALIZER_UNLOCKED;
bool reinicioPendiente = false;
bool tareaCreada = false, busAbierto = false, midiendo = false, continuo = false;
uint32_t tEspera = 0, referencia = 0;

void publicarToF() {
  medicion.actividad = millis();
  portENTER_CRITICAL(&cerrojoToF);
  publicado = medicion;
  portEXIT_CRITICAL(&cerrojoToF);
}

int sondearSensor() {
  Wire.beginTransmission(DIRECCION_TOF);
  return int(Wire.endTransmission());
}

void suspenderToF(const char *motivo, int resultado) {
  midiendo = false;
  medicion.mm = -1;
  medicion.codigo = -1;
  medicion.i2c = resultado;
  medicion.texto = motivo;
  medicion.espera = true;
  tEspera = millis();
}

void falloComunicacion(const char *motivo) {
  const int respuesta = sondearSensor();
  suspenderToF(respuesta == 0 ? motivo : "Sin respuesta en 0x29", respuesta);
}

void iniciarDistancia() {
  ++medicion.intentos;
  midiendo = false;
  medicion.espera = false;
  medicion.mm = medicion.codigo = medicion.i2c = -1;
  medicion.texto = "Iniciando sensor";
  publicarToF();
  if (busAbierto) {
    Wire.end();
    busAbierto = false;
  }
  if (!Wire.begin(SDA_TOF, SCL_TOF, 100000)) {
    suspenderToF("No se pudo abrir I2C", -1);
    return;
  }
  busAbierto = true;
  Wire.setTimeOut(40);
  const int respuesta = sondearSensor();
  if (respuesta != 0) {
    suspenderToF("Sin respuesta en 0x29", respuesta);
    return;
  }
  if (continuo) {
    laser.stopContinuous();
    continuo = false;
  }
  laser.setTimeout(300);
  laser.timeoutOccurred(); // Limpia un posible aviso del intento anterior.
  if (!laser.init() || laser.last_status != 0) {
    falloComunicacion("Responde, pero falla la inicialización");
    return;
  }
  if (!laser.setDistanceMode(VL53L1X::Long) ||
      !laser.setMeasurementTimingBudget(100000) || laser.last_status != 0) {
    falloComunicacion("Error al configurar el VL53L1X");
    return;
  }
  laser.startContinuous(150);
  continuo = true;
  if (laser.last_status != 0) {
    falloComunicacion("No se inició la medición continua");
    return;
  }
  midiendo = true;
  referencia = millis();
  medicion.i2c = 0;
  medicion.texto = "Esperando la primera lectura";
}

void pasoDistancia() {
  portENTER_CRITICAL(&cerrojoToF);
  const bool manual = reinicioPendiente;
  reinicioPendiente = false;
  portEXIT_CRITICAL(&cerrojoToF);

  if (manual || !midiendo) {
    if (manual || !medicion.espera || millis() - tEspera >= REINTENTO_TOF_MS) {
      iniciarDistancia();
    }
  } else {
    const bool lista = laser.dataReady();
    if (laser.last_status != 0) {
      falloComunicacion("Error I2C al consultar la medición");
    } else if (lista) {
      const int mm = laser.read(false);  // No esperar otra muestra.
      if (laser.last_status != 0 || laser.timeoutOccurred()) {
        falloComunicacion("Error al leer la medición");
      } else {
        referencia = medicion.ultima = millis();
        ++medicion.muestras;
        medicion.codigo = int(laser.ranging_data.range_status);
        const bool valida = laser.ranging_data.range_status == VL53L1X::RangeValid &&
                            mm > 0 && mm < 65535;
        medicion.mm = valida ? mm : -1;
        medicion.texto = valida ? "Lectura válida" : "Medida no válida";
      }
    } else if (millis() - referencia >= ESPERA_MEDIDA_MS) {
      falloComunicacion("Responde, pero no entrega mediciones");
    }
  }
  publicarToF();
}

void tareaDistancia(void *) {
  for (;;) {
    pasoDistancia();
    vTaskDelay(pdMS_TO_TICKS(25));
  }
}

void leerDistancia() {
  portENTER_CRITICAL(&cerrojoToF);
  actual = publicado;
  portEXIT_CRITICAL(&cerrojoToF);
  if (!tareaCreada || millis() - actual.actividad > 2500) {
    actual.mm = actual.codigo = actual.i2c = -1;
    actual.texto = tareaCreada ? "Tarea del sensor sin respuesta" : "No se creó la tarea del sensor";
    actual.espera = false;
  }
  distancia = actual.mm;
  codigoToF = actual.codigo;
  estadoToF = actual.texto;
}


// Audio. Solo las respuestas recientes 0x42 describen el estado de reproducción.
// Un acuse 0x41 no es suficiente. Ningún dato UART demuestra que salga sonido.
constexpr uint8_t Q_ESTADO=1, Q_VOLUMEN=2, Q_PISTAS=4;
constexpr uint32_t ESPERA_UART_MS=750, VIGENCIA_ESTADO_MS=3600;
uint32_t pausaActual=0;

uint16_t controlMP3(const uint8_t *p) {
  uint16_t suma=0;
  for(int i=1;i<=6;i++)suma+=p[i];
  return uint16_t(0U-suma);
}

void enviarMP3(uint8_t orden,uint16_t valor) {
  uint8_t p[10]={0x7E,0xFF,0x06,orden,0,uint8_t(valor>>8),uint8_t(valor),0,0,0xEF};
  const uint16_t suma=controlMP3(p);
  p[7]=uint8_t(suma>>8);p[8]=uint8_t(suma);
  Serial1.write(p,sizeof(p));tTx=millis();
}

void cancelarConsultas() {
  consultas=pregunta=sinRespuesta=0;
  errorConsulta=estadoMP3=-1;
}

void cerrarAudio(int evento) {
  cancelarConsultas();
  faseAudio=0;pista=0;eventoAudio=evento;pistaRespaldo=false;
}

void pararAudio(bool forzar) {
  if(!pista && !forzar)return;
  enviarMP3(0x16,0);
  if(pista)registrar("PARADA",pista,0);
  cerrarAudio(3);errorMp3=-1;
}

void iniciarMP3() {
  enviarMP3(0x16,0);delay(120);
  enviarMP3(0x06,volumen);delay(160);
  enviarMP3(0x48,0);pregunta=0x48;consultas=Q_VOLUMEN;
}

void consultarMP3() {
  consultas=Q_ESTADO|Q_VOLUMEN|Q_PISTAS;
  sinRespuesta=0;errorConsulta=-1;
  volumenLeido=pistas=-1;
}

// Se puede cancelar o reemplazar una selección incluso durante la pausa.
bool seleccionarPista(int numero, bool saludo) {
  if(bajaTension || numero<1 || numero>4)return false;
  if(!saludo && !botonesPermitidos)return false;
  if(!manual && !saludo && numero==4)return false;
  if(pista==numero) {pararAudio(true);return true;}
  if(!INTERRUMPIR_SALUDO && pista==4 && !manual)return false;
  const bool cambiar=pista!=0;
  if(cambiar)pararAudio(false);
  cancelarConsultas();
  pista=numero;pistaManual=manual;pistaRespaldo=(!manual && falloDistancia && !saludo);
  errorMp3=volumenLeido=-1;eventoAudio=1;
  conteoRealizado=false;enviarVolumen=false;
  tOrden=millis();
  if(cambiar) {
    pausaActual=uint32_t(cfg.pausa);faseAudio=1;
  } else {
    enviarMP3(0x06,volumen);
    pausaActual=PAUSA_ORDEN_MS;faseAudio=2;
  }
  return true;
}

void confirmarPista() {
  if(!pista || faseAudio || conteoRealizado)return;
  conteoRealizado=true;
  if(!pistaManual)++confirmados[pista-1];
  registrar("CONFIRMADA",pista,0);
}

void atenderAudio() {
  uint32_t ahora=millis();
  if(faseAudio) {
    if(!pistaManual && !pistaRespaldo && perdiendo)return;
    const uint32_t transcurrido=ahora-tOrden;
    if(faseAudio==1 && transcurrido>=pausaActual-PAUSA_ORDEN_MS) {
      enviarMP3(0x06,volumen);faseAudio=2;enviarVolumen=false;
    } else if(faseAudio==2 && transcurrido>=pausaActual && ahora-tTx>=PAUSA_ORDEN_MS) {
      enviarMP3(0x12,uint16_t(pista)); // /mp3/0001.mp3 a /mp3/0004.mp3
      tAudio=tConsulta=millis();
      faseAudio=0;eventoAudio=2;consultas=Q_ESTADO|Q_VOLUMEN;
      if(pistaManual)++pruebas[pista-1];else ++pedidos[pista-1];
      registrar("ORDEN_AUDIO",pista,0);
    }
    return;
  }
  if(enviarVolumen && ahora-tTx>=PAUSA_ORDEN_MS) {
    pregunta=0;enviarMP3(0x06,volumen);enviarVolumen=false;
    volumenLeido=-1;consultas|=Q_VOLUMEN;return;
  }
  if(pregunta) {
    if(ahora-tTx<ESPERA_UART_MS)return;
    if(pregunta==0x42 && sinRespuesta<2)++sinRespuesta;
    pregunta=0;
  }
  if(ahora-tTx<240)return;
  if(pista) {
    if(ahora-tAudio<650)return;
    if(sinRespuesta<2 && ahora-tConsulta>=2200)consultas|=Q_ESTADO;
  }
  if(consultas & Q_ESTADO) {
    consultas&=~Q_ESTADO;pregunta=0x42;tConsulta=ahora;
  } else if(consultas & Q_VOLUMEN) {
    consultas&=~Q_VOLUMEN;pregunta=0x43;
  } else if(consultas & Q_PISTAS) {
    consultas&=~Q_PISTAS;pregunta=0x48;
  } else return;
  enviarMP3(pregunta,0);
}

void interpretarMP3(uint8_t op,int valor) {
  respondeMp3=true;tRx=millis();
  if(op==0x3B && (valor&2)) {
    pistas=-1;errorMp3=-1;registrar("TARJETA_RETIRADA",pista,0);cerrarAudio(5);return;
  }
  if((op==0x3A || op==0x3F) && (valor&2)) {
    if(eventoAudio==5)eventoAudio=0;
    if(!faseAudio)consultas|=Q_PISTAS;
    return;
  }
  if(op==0x3D && pista && !faseAudio) {
    // Algunas variantes devuelven el índice físico de la SD, no el nombre.
    confirmarPista();registrar("FIN_AUDIO",pista,0);cerrarAudio(4);return;
  }
  if(op==0x40) {
    if(pregunta) {
      errorConsulta=valor;if(pregunta==0x42)sinRespuesta=2;
      pregunta=0;
    } else if(!faseAudio) {
      errorMp3=valor;registrar("ERROR_MP3",pista,0);cerrarAudio(6);
    }
    return;
  }
  if(op!=pregunta || !pregunta || tRx-tTx>=ESPERA_UART_MS)return;
  if(op==0x48)pistas=valor==65535?-1:valor;
  if(op==0x43)volumenLeido=valor<=30?valor:-1;
  if(op==0x42) {
    const int estado=valor&255;
    estadoMP3=estado<=2?estado:-1;tEstado=tRx;
    sinRespuesta=estadoMP3<0?2:0;
    if(estadoMP3==1)confirmarPista();
    if(estadoMP3==0 && pista && (conteoRealizado || tRx-tAudio>=1800)) {
      registrar("DETENIDO_MP3",pista,0);
      pista=0;pistaRespaldo=false;eventoAudio=7;
    }
  }
  pregunta=0;
}

void recibirMP3() {
  static uint8_t trama[10];
  static uint8_t usados = 0;
  static uint32_t ultimoByte = 0;
  while (Serial1.available() > 0) {
    const uint8_t b = uint8_t(Serial1.read());
    if (millis() - ultimoByte > 180) usados = 0;
    ultimoByte = millis();
    if (!usados && b != 0x7E) continue;
    trama[usados++] = b;
    if (usados != sizeof(trama)) continue;
    if (trama[1] == 0xFF && trama[2] == 6 && trama[9] == 0xEF &&
        controlMP3(trama) == uint16_t((trama[7] << 8) | trama[8])) {
      interpretarMP3(trama[3], (trama[5] << 8) | trama[6]);
      usados = 0;
    } else {
      // Conservar un posible inicio válido después de una trama incompleta.
      uint8_t i = 1;
      while (i < usados && trama[i] != 0x7E) ++i;
      usados -= i;
      memmove(trama, trama + i, usados);
    }
  }
}


// LEDC cambió de canal a pin en esp32 3.x. Solo GPIO 14 controla el MOSFET.
bool iniciarPWM() {
  if(bajaTension)return false;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcAttach(PIN_TIRA,FRECUENCIA_PWM,8);
#else
  if(ledcSetup(0,FRECUENCIA_PWM,8)<=0)return false;
  ledcAttachPin(PIN_TIRA,0);return true;
#endif
}

void escribirPWM(int duty) {
  if(!pwmOK || duty==dutyAnterior)return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if(!ledcWrite(PIN_TIRA,uint32_t(duty))) {
    ledcDetach(PIN_TIRA);pinMode(PIN_TIRA,OUTPUT);digitalWrite(PIN_TIRA,LOW);
    pwmOK=false;registrar("ERROR_PWM",0,0);return;
  }
#else
  ledcWrite(0,uint32_t(duty));
#endif
  dutyAnterior=duty;
}

void leerLuz(uint32_t ahora) {
  if(ahora-tADC<80)return;
  tADC=ahora;
  int suma=0;
  for(int i=0;i<8;i++)suma+=analogRead(PIN_LUZ);
  luz=suma/8;
  const bool mal=luz<0 || luz>4095;
  if(mal!=falloADC)registrar(mal?"ERROR_ADC":"ADC_OK",0,0);
  falloADC=mal;
  if(mal)return;
  // Media exponencial e histéresis para evitar parpadeos cerca de cada corte.
  const bool inicial=luzFiltrada<0;
  luzFiltrada=inicial?luz:((3*luzFiltrada+luz+2)/4);
  const int x=cfg.invertir?4095-luzFiltrada:luzFiltrada;
  const int margen=inicial?0:35;
  while(nivelLuz<4 && x>=cfg.cortes[nivelLuz]+margen)++nivelLuz;
  while(nivelLuz>0 && x<cfg.cortes[nivelLuz-1]-margen)--nivelLuz;
}

int objetivoLED() {
  if(!pwmOK || bajaTension)return 0;
  if(manual)return brilloManual;
  if(fase!=VISITA && fase!=ESPERANDO_SALIDA)return 0;
  if(fase==ESPERANDO_SALIDA)return brilloObjetivo;
  if(falloADC || cfg.respaldo || luzFiltrada<0)return RESERVA_LUZ;
  return cfg.brillo[nivelLuz];
}

void actualizarLED(uint32_t ahora) {
  const int objetivo=objetivoLED();
  if(objetivo!=brilloObjetivo) {
    inicioBrillo=brilloActual;tRampa=ahora;brilloObjetivo=objetivo;
  }
  if(ahora-tPWM<10)return;
  tPWM=ahora;
  uint32_t dt=ahora-tRampa;
  const int antes=brilloActual;
  if(!pwmOK || bajaTension)brilloActual=0;
  else if(dt>=uint32_t(cfg.rampa))inicioBrillo=brilloActual=brilloObjetivo;
  else brilloActual=inicioBrillo+(brilloObjetivo-inicioBrillo)*int(dt)/cfg.rampa;
  escribirPWM((brilloActual*255+50)/100);
  if(!pwmOK)brilloActual=0;
  if((antes==0)!=(brilloActual==0))registrar(brilloActual?"LUZ_ON":"LUZ_OFF",0,0);
}


// Máquina de estados del visitante. La espera de salida empieza al perder la
// presencia. Una vuelta antes del límite no dispara una bienvenida nueva.
void terminarVisita(const char *motivo) {
  if(fase==VISITA || fase==ESPERANDO_SALIDA) {
    const uint64_t fin=(fase==ESPERANDO_SALIDA || perdiendo)?inicioAusencia:desdeInicio();
    const uint64_t duracion=fin-inicioVisita;
    msPresencia+=duracion;
    ultimas[completadas%N_HIST]=uint32_t(duracion/1000ULL);
    ++completadas;
    registrar(motivo,0,duracion);
  }
  fase=LIBRE;perdiendo=false;
}

void activarVisita() {
  fase=VISITA;perdiendo=false;
  ++visitas;inicioVisita=desdeInicio();
  registrar("INICIO_VISITA",0,0);
  if(!bajaTension)seleccionarPista(4,true);
}

void presencia(uint32_t ahora) {
  const bool averia=actual.espera || !tareaCreada || actual.i2c<0 ||
                    (actual.muestras && ahora-actual.ultima>1800);
  if(averia && !vigilanciaFallo){tFallo=ahora;vigilanciaFallo=true;}
  if(!averia)vigilanciaFallo=false;
  if(!falloDistancia && averia && ahora-tFallo>=1200) {
    falloDistancia=true;registrar("ERROR_TOF",0,0);
  } else if(falloDistancia && !averia && actual.muestras && ahora-actual.ultima<500 && actual.codigo>=0) {
    falloDistancia=false;registrar("TOF_OK",0,0);
    if(pistaRespaldo)pararAudio(false);
  }
  if(manual) {botonesPermitidos=!bajaTension;return;}
  const bool cerca=!averia && distancia>0 && distancia<=cfg.cm*10 &&
                   actual.muestras && ahora-actual.ultima<=500;
  if(fase==ESPERANDO_SALIDA && ahora-tAusente>=uint32_t(cfg.salida)) {
    terminarVisita("FIN_VISITA");
  }
  if(fase==LIBRE && cerca) {
    fase=CONFIRMANDO;tCandidato=ahora;
  }
  if(fase==CONFIRMANDO) {
    if(!cerca)fase=LIBRE;
    else if(ahora-tCandidato>=uint32_t(cfg.espera))activarVisita();
  } else if(fase==VISITA) {
    if(cerca)perdiendo=false;
    else {
      if(!perdiendo) {perdiendo=true;tAusente=ahora;inicioAusencia=desdeInicio();}
      if(ahora-tAusente>=FILTRO_SALIDA_MS) {
        pararAudio(true);
        fase=ESPERANDO_SALIDA;perdiendo=false;
        registrar("AUSENCIA",0,0);
        if(ahora-tAusente>=uint32_t(cfg.salida))terminarVisita("FIN_VISITA");
      }
    }
  } else if(fase==ESPERANDO_SALIDA && cerca) {
    // Descontar los segundos de ausencia en el cálculo de permanencia.
    inicioVisita+=desdeInicio()-inicioAusencia;
    fase=VISITA;perdiendo=false;registrar("REGRESO",0,0);
  }
  // Con un fallo real del bus, permitir la narración sin contar visitas.
  // Una simple medición fuera de alcance no es una avería de comunicación.
  botonesPermitidos=!bajaTension && ((fase==VISITA && cerca) || falloDistancia);
}

void leerBotones(uint32_t ahora) {
  bool usado=false;
  for(int i=0;i<3;i++) {
    const bool presionado=digitalRead(BOTONES[i])==LOW;
    if(presionado!=bruto[i]) {bruto[i]=presionado;inicioCambio[i]=ahora;}
    if(bruto[i]!=pulsado[i] && ahora-inicioCambio[i]>=35) {
      pulsado[i]=presionado;
      if(presionado) {
        ++pulsaciones[i];
        if(i==2) {
          pararAudio(true);
        } else if(!usado && botonesPermitidos) {
          seleccionarPista(i+1,false);usado=true;
        }
      }
    }
  }
}

bool validarAjustes(const int *v) {
  if(v[0]<10 || v[0]>400 || v[1]<500 || v[1]>30000 ||
     v[2]<500 || v[2]>120000 || v[3]<300 || v[3]>5000 ||
     v[4]<100 || v[4]>10000)return false;
  for(int i=5;i<10;i++)
    if(v[i]<1 || v[i]>100 || (i>5 && v[i]>v[i-1]))return false;
  for(int i=10;i<14;i++)
    if(v[i]<50 || v[i]>4045 || (i>10 && v[i]-v[i-1]<100))return false;
  return (v[14]==0 || v[14]==1) && (v[15]==0 || v[15]==1);
}

void procesarPeticion() {
  Peticion p;
  if(xQueueReceive(solicitudes,&p,0)!=pdTRUE)return;
  if(millis()-p.marca>=600)return;  // Descartar órdenes que ya vencieron.
  Resultado r={p.id,200,"Hecho."};
  const int v=p.arg[0];
  switch(p.tipo) {
    case RELOJ:
      if(v<1704067200 || v>2147483646) {r.codigo=400;r.texto="Revisa la fecha del celular.";break;}
      baseReloj=int64_t(v)*1000-int64_t(desdeInicio());
      registrar("HORA_CELULAR",0,0);r.texto="Hora sincronizada con el celular.";break;
    case MODO:
      if(manual!=(v==1)) {
        pararAudio(true);terminarVisita("FIN_CAMBIO_MODO");
        manual=v==1;brilloManual=0;botonesPermitidos=manual && !bajaTension;
        registrar(manual?"MODO_MANUAL":"MODO_AUTO",0,0);
      }
      r.texto=manual?"Modo manual activo.":"Detección automática activa.";break;
    case MANUAL_LED:
      if(!manual || !pwmOK || bajaTension){r.codigo=409;r.texto="Luz manual no disponible.";break;}
      brilloManual=v;registrar("BRILLO_MANUAL",0,0);r.texto="Brillo manual aplicado.";break;
    case VOLUMEN_MP3:
      if(bajaTension){r.codigo=409;r.texto="Revisa la alimentación.";break;}
      volumen=v;enviarVolumen=true;volumenLeido=-1;
      registrar("VOLUMEN",0,0);r.texto="Volumen solicitado.";break;
    case PISTA:
      if(!seleccionarPista(v,false)){r.codigo=409;r.texto="Se necesita presencia o modo manual para esa pista.";}
      else r.texto=pista?"Selección recibida.":"Parada solicitada.";
      break;
    case PARAR:pararAudio(true);r.texto="Parada solicitada.";break;
    case CONSULTA:
      if(faseAudio || pregunta || consultas){r.codigo=409;r.texto="Consulta en curso. Espera un momento.";break;}
      consultarMP3();r.texto="Consultando sin interrumpir el audio.";break;
    case REINICIO_TOF:
      if(!tareaCreada){r.codigo=503;r.texto="Reinicia la placa con la alimentación verificada.";break;}
      portENTER_CRITICAL(&cerrojoToF);reinicioPendiente=true;portEXIT_CRITICAL(&cerrojoToF);
      r.texto="Reinicio del sensor solicitado.";break;
    case AJUSTES:
      if(!validarAjustes(p.arg)){r.codigo=400;r.texto="Revisa los límites de brillo, luz y tiempos.";break;}
      cfg.cm=v;cfg.espera=p.arg[1];cfg.salida=p.arg[2];cfg.pausa=p.arg[3];cfg.rampa=p.arg[4];
      for(int i=0;i<5;i++)cfg.brillo[i]=p.arg[5+i];
      for(int i=0;i<4;i++)cfg.cortes[i]=p.arg[10+i];
      cfg.invertir=p.arg[14];cfg.respaldo=p.arg[15];
      luzFiltrada=-1;
      if(fase==CONFIRMANDO)fase=LIBRE;
      registrar("AJUSTES",0,0);r.texto="Ajustes aplicados hasta el próximo reinicio.";break;
    case MUESTRA:
      if(bajaTension || !tareaSD || !registrar("MUESTRA",pista,0)) {
        r.codigo=503;r.texto="No hay espacio en la cola de registro.";
      } else r.texto="Muestra en cola. Comprueba las filas escritas.";
      break;
    case REINTENTAR_SD:
      if(!tareaSD){r.codigo=503;r.texto="Servicio de registro no disponible.";break;}
      remontar.store(true);r.texto="Se volverá a montar el lector HW-125.";break;
    default:r.codigo=400;r.texto="Acción desconocida.";
  }
  xQueueOverwrite(respuestas,&r);
}



// La web solo recibe instantáneas. Una descarga o un celular lento nunca
// ejecutan el ciclo de control ni toman el bus I2C.
static Instantanea instantanea;
size_t largo=0;
bool excedido=false;

void agregarJSON(const char *formato, ...) __attribute__((format(printf,1,2)));
void agregarJSON(const char *formato, ...) {
  if(excedido)return;
  va_list args;
  va_start(args,formato);
  const size_t libre=sizeof(instantanea.json)-largo;
  int n=vsnprintf(instantanea.json+largo,libre,formato,args);
  va_end(args);
  if(n<0 || size_t(n)>=libre){excedido=true;return;}
  largo+=size_t(n);
}

void publicarEstado() {
  largo=0;excedido=false;
  const uint32_t ahora=millis();
  uint32_t avance=0;
  if(fase==CONFIRMANDO)avance=ahora-tCandidato;
  if(fase==ESPERANDO_SALIDA)avance=ahora-tAusente;
  uint64_t duracion=0;
  if(fase==VISITA || fase==ESPERANDO_SALIDA)
    duracion=((fase==ESPERANDO_SALIDA || perdiendo)?inicioAusencia:desdeInicio())-inicioVisita;
  const int visible=((estadoMP3>0 || pista) && ahora-tEstado>VIGENCIA_ESTADO_MS)?-1:estadoMP3;
  const int edadEstado=visible>=0?int((ahora-tEstado)/1000):-1;
  const bool sinEstado=pista && !faseAudio && visible<0 && (sinRespuesta || ahora-tAudio>=1650);
  agregarJSON("{\"v\":4,\"boot\":\"%08lX\",\"s\":%llu,\"epoch\":%lu,\"manual\":%d,\"brown\":%d,\"red\":%d,\"clientes\":%d,",
    (unsigned long)arranque,(unsigned long long)(desdeInicio()/1000),(unsigned long)unixAhora(),
    int(manual),int(bajaTension),int(redOK.load()),clientes.load());
  agregarJSON("\"fase\":%d,\"avance\":%lu,\"dur\":%llu,\"permiso\":%d,\"mm\":%d,\"tof\":\"%s\",\"fallo\":%d,\"i2c\":%d,\"codigo\":%d,\"muestras\":%lu,\"intentos\":%lu,\"edad\":%ld,",
    int(fase),(unsigned long)avance,(unsigned long long)(duracion/1000),int(botonesPermitidos),distancia,
    estadoToF,int(falloDistancia),actual.i2c,codigoToF,(unsigned long)actual.muestras,
    (unsigned long)actual.intentos,actual.muestras?long((ahora-actual.ultima)/1000):-1L);
  agregarJSON("\"adc\":%d,\"luz\":%d,\"nivel\":%d,\"reserva\":%d,\"led\":%d,\"objetivo\":%d,\"pwm\":%d,\"ledManual\":%d,\"ledSeg\":%llu,",
    luz,luzFiltrada,nivelLuz,int(falloADC || cfg.respaldo),brilloActual,brilloObjetivo,int(pwmOK),brilloManual,
    (unsigned long long)(msLED/1000));
  agregarJSON("\"vol\":%d,\"leido\":%d,\"pista\":%d,\"evento\":%d,\"mp3\":%d,\"edadMP3\":%d,\"sinEstado\":%d,\"error\":%d,\"errQ\":%d,\"archivos\":%d,\"uart\":%ld,\"ocupado\":%d,",
    volumen,volumenLeido,pista,eventoAudio,visible,edadEstado,int(sinEstado),errorMp3,errorConsulta,
    pistas,respondeMp3?long((ahora-tRx)/1000):-1L,int(faseAudio || pregunta || consultas));
  agregarJSON("\"sd\":%d,\"servSD\":%d,\"filas\":%lu,\"cola\":%d,\"perdidas\":%lu,\"fallosSD\":%lu,\"visitas\":%lu,\"fin\":%lu,\"media\":%llu,",
    int(sdOK.load()),int(tareaSD),(unsigned long)escritas.load(),filas?int(uxQueueMessagesWaiting(filas)):0,
    (unsigned long)descartadas,(unsigned long)fallosSD.load(),(unsigned long)visitas,(unsigned long)completadas,
    (unsigned long long)(completadas?msPresencia/completadas/1000:0));
  agregarJSON("\"cfg\":[%d,%d,%d,%d,%d",cfg.cm,cfg.espera,cfg.salida,cfg.pausa,cfg.rampa);
  for(int x:cfg.brillo)agregarJSON(",%d",x);
  for(int x:cfg.cortes)agregarJSON(",%d",x);
  agregarJSON(",%d,%d],\"b\":[%d,%d,%d],\"n\":[%lu,%lu,%lu],\"pedidos\":[",
    int(cfg.invertir),int(cfg.respaldo),int(pulsado[0]),int(pulsado[1]),int(pulsado[2]),
    (unsigned long)pulsaciones[0],(unsigned long)pulsaciones[1],(unsigned long)pulsaciones[2]);
  for(int j=0;j<4;j++)agregarJSON("%s%lu",j?",":"",(unsigned long)pedidos[j]);
  agregarJSON("],\"confirmados\":[");
  for(int j=0;j<4;j++)agregarJSON("%s%lu",j?",":"",(unsigned long)confirmados[j]);
  agregarJSON("],\"pruebas\":[");
  for(int j=0;j<4;j++)agregarJSON("%s%lu",j?",":"",(unsigned long)pruebas[j]);
  agregarJSON("],\"hist\":[");
  const uint32_t n=completadas>N_HIST?N_HIST:completadas;
  for(uint32_t j=0;j<n;j++)agregarJSON("%s%lu",j?",":"",(unsigned long)ultimas[(completadas-n+j)%N_HIST]);
  agregarJSON("]}");
  if(excedido)instantanea.json[0]='\0';
  instantanea.publicada=millis();
  xQueueOverwrite(estados,&instantanea);
}

void ciclo() {
  recibirMP3();
  leerDistancia();
  const uint32_t ahora=millis();
  const uint64_t trans=desdeInicio();
  if(brilloActual>0)msLED+=trans-tiempoPrevio;
  tiempoPrevio=trans;
  leerLuz(ahora);
  presencia(ahora);
  leerBotones(ahora);
  const bool orden=uxQueueMessagesWaiting(solicitudes)!=0;
  if(orden)procesarPeticion();
  atenderAudio();
  actualizarLED(millis());
  static uint32_t tPanel=0,tInforme=0,tRegistro=0;
  static bool sdAnterior=false;
  const bool montada=sdOK.load();
  if(montada!=sdAnterior) {
    sdAnterior=montada;registrar(montada?"SD_OK":"ERROR_SD",0,0);
  }
  if(fase==VISITA && ahora-tRegistro>=10000) {
    tRegistro=ahora;registrar("LECTURA",pista,0);
  } else if(fase==LIBRE)tRegistro=ahora;
  if(orden || ahora-tPanel>=140) {tPanel=ahora;publicarEstado();}
  if(ahora-tInforme>=2500) {
    tInforme=ahora;
    Serial.printf("V4 mm=%d ToF=%s fase=%d LDR=%d LED=%d%% MP3=%d estado=%d error=%d SD=%d visitas=%lu\n",
      distancia,estadoToF,int(fase),luzFiltrada,brilloActual,pista,estadoMP3,errorMp3,int(montada),(unsigned long)visitas);
  }
}

void tareaControl(void *) {
  tiempoPrevio=desdeInicio();
  registrar("ARRANQUE",0,0);
  if(bajaTension)registrar("REINICIO_BAJA_TENSION",0,0);
  if(!pwmOK && !bajaTension)registrar("ERROR_PWM",0,0);
  for(;;) {
    ciclo();
    vTaskDelay(pdMS_TO_TICKS(5)>0?pdMS_TO_TICKS(5):1);
  }
}


// Servidor local. Las acciones requieren POST con una cabecera del panel.
// El navegador no envía datos a Internet ni reintenta automáticamente órdenes.
void texto(int codigo,const char *mensaje) {
  panel.sendHeader("Cache-Control","no-store");
  panel.send(codigo,"text/plain; charset=utf-8",mensaje);
}

void estadoWeb() {
  static Instantanea copia;
  if(!controlOK || xQueuePeek(estados,&copia,0)!=pdTRUE || !copia.json[0] || millis()-copia.publicada>2000) {
    texto(503,"Control no disponible.");return;
  }
  panel.sendHeader("Cache-Control","no-store");
  panel.send(200,"application/json",copia.json);
}

bool numeroWeb(const char *clave,int minimo,int maximo,int *salida) {
  if(!panel.hasArg(clave))return false;
  const String valor=panel.arg(clave);
  if(!valor.length() || valor.length()>10)return false;
  int64_t v=0;
  for(size_t i=0;i<valor.length();i++) {
    if(valor[i]<'0' || valor[i]>'9')return false;
    v=v*10+(valor[i]-'0');
  }
  if(v<minimo || v>maximo)return false;
  *salida=int(v);return true;
}

void accionWeb() {
  if(!controlOK){texto(503,"Control no disponible.");return;}
  if(panel.header("X-Puno-S3")!="control"){texto(403,"Abre el panel local de la V4.");return;}
  Peticion p={};
  p.id=++secuencia;
  if(!numeroWeb("op",RELOJ,REINTENTAR_SD,&p.tipo)) {texto(400,"Acción inválida.");return;}
  int minimo=0,maximo=-1;
  switch(p.tipo) {
    case RELOJ:minimo=1704067200;maximo=2147483646;break;
    case MODO:maximo=1;break;
    case MANUAL_LED:maximo=100;break;
    case VOLUMEN_MP3:maximo=30;break;
    case PISTA:minimo=1;maximo=4;break;
    case AJUSTES:
      for(int i=0;i<N_DATOS;i++) {
        char nombre[10];snprintf(nombre,sizeof(nombre),"c%d",i);
        if(!numeroWeb(nombre,0,120000,&p.arg[i])) {texto(400,"Ajustes incompletos.");return;}
      }
      break;
    default:break;
  }
  if(maximo>=0 && !numeroWeb("valor",minimo,maximo,&p.arg[0])) {texto(400,"Valor fuera de rango.");return;}
  p.marca=millis();
  if(xQueueSend(solicitudes,&p,0)!=pdTRUE){texto(503,"Control ocupado.");return;}
  Resultado r;
  while(xQueueReceive(respuestas,&r,pdMS_TO_TICKS(600))==pdTRUE) {
    if(r.id==p.id){texto(r.codigo,r.texto);return;}
  }
  texto(503,"Sin confirmación. Comprueba el estado antes de repetir.");
}

void descargarCSV() {
  if(!tareaSD || !accesoSD || !sdOK.load()){texto(503,"El lector HW-125 no está disponible.");return;}
  if(xSemaphoreTake(accesoSD,pdMS_TO_TICKS(450))!=pdTRUE){texto(503,"Tarjeta ocupada. Vuelve a intentar.");return;}
  File f=SD.open(RUTA_CSV,FILE_READ);
  if(!f) {
    xSemaphoreGive(accesoSD);texto(404,"No se encontró el registro en la microSD.");return;
  }
  panel.sendHeader("Cache-Control","no-store");
  panel.sendHeader("Content-Disposition","attachment; filename=PUNO_V4.CSV");
  panel.streamFile(f,"text/csv; charset=utf-8");
  f.close();xSemaphoreGive(accesoSD);
}

void conectarRed() {
  tRed=millis();
  WiFi.mode(WIFI_AP);
  redOK.store(WiFi.softAP(RED_LOCAL,CLAVE_LOCAL,1,0,3));
  if(redOK.load()){panel.begin();Serial.println(WiFi.softAPIP());}
  else Serial.println("No arrancó la red. El control continúa sin WiFi.");
}

void iniciarPanel() {
  static const char *cabeceras[]={"X-Puno-S3"};
  panel.collectHeaders(cabeceras,sizeof(cabeceras)/sizeof(cabeceras[0]));
  panel.on("/",HTTP_GET,[](){
    panel.sendHeader("Cache-Control","no-store");
    panel.send_P(200,"text/html; charset=utf-8",PAGINA);
  });
  panel.on("/estado",HTTP_GET,estadoWeb);
  panel.on("/accion",HTTP_POST,accionWeb);
  panel.on("/metricas.csv",HTTP_GET,descargarCSV);
  panel.onNotFound([](){texto(404,"Abre http://192.168.4.1/");});
  conectarRed();
}

void setup() {
  pinMode(PIN_TIRA,OUTPUT);digitalWrite(PIN_TIRA,LOW);
  bajaTension=(esp_reset_reason()==ESP_RST_BROWNOUT);
  pinMode(PIN_DIVISOR,OUTPUT);digitalWrite(PIN_DIVISOR,HIGH);
  pinMode(PIN_LUZ,INPUT);analogReadResolution(12);
  for(int i=0;i<3;i++)pinMode(BOTONES[i],INPUT_PULLUP);
  Serial.begin(115200);
  Serial1.begin(9600,SERIAL_8N1,RX_AUDIO,TX_AUDIO);
  pwmOK=iniciarPWM();escribirPWM(0);
  arranque=esp_random();
  solicitudes=xQueueCreate(3,sizeof(Peticion));
  respuestas=xQueueCreate(1,sizeof(Resultado));
  estados=xQueueCreate(1,sizeof(Instantanea));
  accesoSD=xSemaphoreCreateMutex();
  filas=xQueueCreate(48,sizeof(Linea));
  delay(1500);
  enviarMP3(0x16,0);
  if(!bajaTension && accesoSD && filas) {
    tareaSD=xTaskCreate(tareaDisco,"registro",6144,nullptr,1,nullptr)==pdPASS;
  }
  while(millis()<3200)delay(10);
  if(!bajaTension)iniciarMP3();
  publicado.actividad=millis();
  tareaCreada=xTaskCreate(tareaDistancia,"VL53L1X",6144,nullptr,1,nullptr)==pdPASS;
  for(int i=0;i<3;i++)bruto[i]=pulsado[i]=(digitalRead(BOTONES[i])==LOW);
  if(solicitudes && respuestas && estados) {
    controlOK=xTaskCreate(tareaControl,"guia",8192,nullptr,2,nullptr)==pdPASS;
  }
  if(!controlOK)Serial.println("Sin memoria para el control. La tira permanece apagada.");
  iniciarPanel();
}

void loop() {
  if(redOK.load()) {
    panel.handleClient();
    static uint32_t tClientes=0;
    if(millis()-tClientes>=2000) {
      tClientes=millis();
      clientes.store(WiFi.softAPgetStationNum());
      if(WiFi.getMode()==WIFI_OFF) {redOK.store(false);panel.stop();}
    }
  } else if(millis()-tRed>=5000)conectarRed();
  delay(2);
}


// Panel autónomo. No necesita archivos adicionales en la microSD.
const char PAGINA[] PROGMEM = R"PUNOS3(<!doctype html>
<html lang="es">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="theme-color" content="#0a4246">
<title>Puno · Guía interactiva</title>
<style>
:root{--bg:#f5f5ef;--ink:#143439;--teal:#096459;--dim:#52696a;--line:#dee4df;--soft:#e7f2ed;--clay:#a54225;--peach:#fff0de;--serif:Georgia,'Times New Roman',serif}
*{box-sizing:border-box}body{margin:0;background:var(--bg);font:15px/1.48 system-ui,-apple-system,sans-serif;color:var(--ink);font-variant-numeric:tabular-nums}
[hidden]{display:none!important}main{max-width:1050px;width:93%;margin:auto;padding:24px 0}
h1,h2,h3,p,dl,dd{margin:0}h1{font:600 27px/1.05 var(--serif);letter-spacing:-.7px}h1 span{font:500 16px/1.4 system-ui;letter-spacing:0;color:var(--dim);margin-left:7px}
h2{font:600 23px/1.2 var(--serif);letter-spacing:-.4px}h3{font-size:16px}p,small,dt,footer{color:var(--dim);font-size:14px}p{line-height:1.55}
button,a,input{font:inherit}button,a{display:inline-flex;align-items:center;justify-content:center;gap:7px;text-decoration:none;font-weight:650;border:1px solid transparent;padding:10px 14px;min-height:43px;border-radius:11px;cursor:pointer;background:var(--soft);color:var(--teal);font-size:14px;line-height:1.25;touch-action:manipulation}
button:hover:not(:disabled),a:hover{filter:brightness(.95)}button:disabled,a[aria-disabled=true]{opacity:.52;cursor:default;pointer-events:none}
button:focus-visible,a:focus-visible,input:focus-visible{outline:3px solid #d17238;outline-offset:2px}
button.solid,a.solid{background:var(--teal);color:white}.stop{color:var(--clay);background:var(--peach)}
svg{flex:none;width:20px;height:20px;fill:none;stroke:currentColor;stroke-width:1.8;stroke-linejoin:round;stroke-linecap:round}
.row,.brand,nav,.switch,header,footer,.actions,.label{display:flex;align-items:center;gap:12px}.row,header,footer,.label{justify-content:space-between}
.brand svg{height:43px;width:43px}.badge{display:inline-flex;align-items:center;gap:7px;background:var(--soft);color:#075446;padding:6px 11px;border-radius:30px;font-size:13px;font-weight:650;line-height:1.35}
.badge:before{content:"";width:7px;height:7px;flex:none;border-radius:50%;background:currentColor}.warn{background:var(--peach);color:#8c3d17}
nav{border-bottom:1px solid #d5ded8;gap:12px;margin:17px 0 20px}nav button{background:transparent;border:none;border-radius:0;color:var(--dim);border-bottom:3px solid transparent;padding:13px 15px;min-height:49px}
nav button[aria-current=page]{color:var(--teal);border-color:var(--teal)}
section,.stack{display:grid;gap:16px;align-content:start}.grid{display:grid;gap:16px;grid-template-columns:1fr 1fr;align-items:start}
article{border-radius:19px;background:#fff;border:1px solid var(--line);padding:22px;display:grid;gap:17px;min-width:0}
.mode{display:flex;align-items:center;gap:16px;justify-content:space-between}.switch{padding:4px;background:#e4e9e4;border-radius:14px;gap:0}.switch button{background:transparent;color:var(--dim);min-height:37px;flex:1}
.switch button[aria-pressed=true]{background:white;color:var(--teal);box-shadow:0 2px 6px #253c3617}
#vista{display:grid;grid-template-columns:1.1fr .9fr;gap:16px;align-items:start}
.hero{isolation:isolate;position:relative;background:#0a4246;overflow:hidden;color:#fff;border:none;min-height:245px;gap:11px;padding:24px}
.hero svg{position:absolute;bottom:0;right:0;width:100%;height:auto;stroke:none;z-index:-1}.hero .caption{color:#b7e2dc}
.caption{font-size:11px;color:var(--dim);text-transform:uppercase;font-weight:750;letter-spacing:1.4px}
.hero strong{font:500 clamp(52px,7vw,78px)/1 var(--serif);letter-spacing:-3px}.hero small{color:#cae3da;font-size:23px;margin-left:5px}
.hero h2{margin-top:4px}.hero p{color:#e1f3ee;max-width:80%}.hero .bar{max-width:68%;background:#ffffff38}.hero .bar i{background:#ffcb88}
.bar{height:8px;border-radius:8px;background:#e4eeea;overflow:hidden}.bar i{display:block;background:#138478;height:100%;width:0;border-radius:8px;transition:width .35s}
.mini{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:12px}.mini>div{display:grid;gap:4px}.mini strong,.big{font-size:27px;letter-spacing:-.9px;line-height:1.2}.mini small{font-size:13px;line-height:1.3}
.mini>div+div{border-left:1px solid var(--line);padding-left:15px}.sub{border-top:1px solid var(--line);padding-top:15px}.tracks{display:grid;gap:9px}
.track{justify-content:start;gap:13px;padding:11px;background:#f5f7f5;border:1px solid #e6ede9;color:var(--ink);text-align:left;min-height:64px}
.track .code{background:white;border:1px solid var(--line);border-radius:9px;color:var(--teal);font-size:13px;width:39px;height:39px;display:grid;place-items:center}
.track small{display:block;font-size:12px;font-weight:500;margin-top:3px}.track svg{margin-left:auto;width:19px;height:19px}
.track[aria-pressed=true]{background:var(--soft);border-color:var(--teal)}.track[aria-pressed=true] .code{background:var(--teal);color:white}
.readout{border-radius:12px;background:#f2f6f3;padding:14px;display:grid;gap:5px}.readout.warn{background:var(--peach)}.readout p{font-size:13px}
.control{display:grid;gap:6px}input[type=range]{accent-color:var(--teal);width:100%;margin:0;height:32px;cursor:pointer}
output{color:var(--teal);font-weight:700}.actions{flex-wrap:wrap;gap:8px}dl>div{display:flex;gap:12px;justify-content:space-between;padding:9px 0;border-bottom:1px solid #edf0eb}dl>div:last-child{border:0}
dd{text-align:right;font-weight:600;font-size:14px;overflow-wrap:anywhere}
.fields,.cuts{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px}.fields label,.cuts label{font-size:14px;display:grid;gap:6px;align-content:end}
input[type=number]{padding:10px;width:100%;min-width:0;font-size:16px;background:#f8faf9;border:1px solid #b4c8bf;border-radius:9px;color:var(--ink)}
input[type=checkbox]{accent-color:var(--teal);width:19px;height:19px;vertical-align:middle;margin:0 6px 0 0}.checks{display:grid;gap:12px}
.lang{display:grid;gap:5px;font-size:14px}.lang small{font-size:12px}#grafico{height:140px;display:flex;gap:4px;align-items:end;border-bottom:1px solid var(--line)}
#grafico div{flex:1;max-width:54px;background:#198272;position:relative;border-radius:5px 5px 0 0}#grafico span{font-size:11px;color:var(--dim);position:absolute;top:-21px;left:50%;transform:translateX(-50%)}
#aviso,#sinred{padding:14px;border-radius:13px;margin-bottom:16px}#nota{background:var(--ink);color:white;padding:14px 21px;max-width:92vw;font-size:14px;border-radius:13px;position:fixed;z-index:3;bottom:18px;left:50%;transform:translateX(-50%);width:max-content;box-shadow:0 6px 30px #0e242622}
#nota:empty{display:none}#alertaLuz{border-radius:9px;padding:10px}#nota.fallo{background:#92391c}footer{padding:17px 0;flex-wrap:wrap;font-size:12px;gap:7px}
@media(max-width:740px){
 main{width:92%;padding-top:16px}#vista,.grid{grid-template-columns:100%}article{padding:17px;gap:15px;border-radius:16px}
 .brand{gap:8px}.brand svg{width:39px;height:39px}h1{font-size:24px}h1 span{font-size:13px;display:block;margin:0}
 .hero{padding:19px;min-height:214px}.hero h2{font-size:22px}.hero p{font-size:13px}.hero .bar{max-width:80%}
 nav{display:grid;grid-template-columns:repeat(4,1fr);gap:2px;margin:12px 0 15px}nav button{padding:9px 2px;gap:4px;font-size:13px;flex-direction:column}
 .mode{align-items:stretch;gap:7px;flex-direction:column-reverse}.mode p{font-size:13px;text-align:center}
 #vista,section,.stack,.grid{gap:12px}.badge{font-size:12px;padding:6px 9px}.mini{gap:8px}.mini strong{font-size:22px}.mini>div+div{padding-left:10px}
 h2{font-size:21px}.actions>*{flex-grow:1}.track{min-height:58px;padding:9px}.row{gap:8px}#nota{bottom:12px}.mini small{font-size:12px}
}
@media(prefers-reduced-motion:reduce){*{transition:none!important}}
</style>
</head>
<body>
<svg xmlns="http://www.w3.org/2000/svg" style="display:none">
<symbol id="play" viewBox="0 0 24 24"><path fill="currentColor" d="M6 4v16l13-8z"/></symbol>
<symbol id="stop" viewBox="0 0 24 24"><rect x="5" y="5" width="14" height="14" rx="2" fill="currentColor"/></symbol>
</svg>
<main>
<header>
 <div class="brand"><svg viewBox="0 0 48 48" aria-hidden="true"><rect width="48" height="48" rx="13" fill="#0a484c" stroke="none"/><circle cx="30" cy="14" r="5" fill="#ffc37b" stroke="none"/><path d="m7 30 12-16 8 11 5-6 9 11M10 35h28M16 39h16" stroke="#e4f4ea" stroke-width="2.3"/></svg>
 <h1>Puno <span>Guía interactiva</span></h1></div>
 <span id="red" class="badge warn" role="status">Conectando</span>
</header>
<nav aria-label="Panel local">
<button data-tab="vivo" aria-current="page"><svg viewBox="0 0 24 24"><path d="M2 12h5l3-9 4 18 3-9h5"/></svg>En vivo</button>
<button data-tab="metricas"><svg viewBox="0 0 24 24"><path d="M3 3v18h18M8 16v-6m5 6V4m5 12v-3"/></svg>Métricas</button>
<button data-tab="ajustes"><svg viewBox="0 0 24 24"><path d="M3 6h5m5 0h8M3 18h8m5 0h5"/><circle cx="10.5" cy="6" r="2.5"/><circle cx="13.5" cy="18" r="2.5"/></svg>Ajustes</button>
<button data-tab="equipo"><svg viewBox="0 0 24 24"><rect x="5" y="5" width="14" height="14" rx="2"/><path d="M9 2v3m6-3v3M9 19v3m6-3v3M2 9h3m-3 6h3m14-6h3m-3 6h3M10 10h4v4h-4z"/></svg>Equipo</button>
</nav>
<div id="sinred" class="warn" role="alert" hidden>Datos detenidos. Conéctate a Puno-S3 y mantén la conexión aunque el celular indique que no hay Internet. Reintentando…</div>
<div id="aviso" class="warn" role="alert" hidden></div>
<section id="vivo">
 <div class="mode"><p id="regla">Esperando datos de la placa…</p>
 <div class="switch" aria-label="Modo de funcionamiento">
 <button id="auto" data-op="2" data-val="0" disabled>Automático</button><button id="manual" data-op="2" data-val="1" disabled>Manual</button>
 </div></div>
 <div id="vista">
 <div class="stack">
 <article class="hero">
 <svg viewBox="0 0 540 244" preserveAspectRatio="xMaxYMax meet" aria-hidden="true">
 <defs><linearGradient id="cielo"><stop stop-color="#0a4246"/><stop offset="1" stop-color="#126065"/></linearGradient><linearGradient id="velo"><stop offset="0" stop-color="#0a4246"/><stop offset=".42" stop-color="#0a4246" stop-opacity=".92"/><stop offset="1" stop-color="#0a4246" stop-opacity="0"/></linearGradient></defs>
 <path fill="url(#cielo)" d="M0 20Q320 80 540 0V244H0Z"/><circle cx="424" cy="82" r="35" fill="#ffc483"/>
 <path fill="#6e9991" d="M180 174 326 85l56 42 36-14 76-62 46 25v110z"/>
 <path fill="#d6e3d6" d="m464 75 30-24 29 16-21-4-7 8-11-6zM305 98l21-13 22 16-21-8-8 6-3-4z"/>
 <path fill="#326e70" d="M197 170 351 91l75 59 48-49 31 19 35-18v95H197Z"/>
 <path fill="#07484b" d="m255 177 116-42 35 14 68-24 66 10v62H255Z"/>
 <path fill="#2f8582" d="M150 165h390v79H150Z"/>
 <path stroke="#a2d1bb" d="M306 172h109m-38 7h77m-13 5h68m-136 9h40m-90 7h50m56 8h90m-142 8h48m-124 11h160" opacity=".62"/>
 <path stroke="#f6cb87" stroke-width="3" d="M417 170h17m-23 6h32m-31 7h14m-26 7h42m-25 7h20"/>
 <path fill="#0d3b3d" d="M463 224q37-20 77-18v38H340Z"/>
 <path stroke="#123c39" stroke-width="3" d="m494 232-8-48m10 37 8-44m6 44 7-57m-7 52-3-25m15 23 12-47m-50 65-11-31"/>
 <path stroke="#d49650" stroke-width="4" d="m486 186-2-9m20 2 1-8m12-6 1-10m16 14 2-8"/>
 <path fill="url(#velo)" d="M0 0h540v244H0Z"/>
 </svg>
 <div class="caption">Distancia · VL53L1X</div>
 <div><strong id="distancia">—</strong><small>cm</small></div>
 <h2 id="presencia">Iniciando</h2>
 <p id="detalle">Esperando la primera lectura.</p>
 <div class="bar"><i id="progreso"></i></div>
 </article>
 <article class="mini">
  <div><small>Visitas</small><strong id="visitas">—</strong></div>
  <div><small>Brillo LED</small><strong id="brillo">—</strong></div>
  <div><small>Volumen</small><strong id="volumen">—</strong></div>
 </article>
 <article>
  <div class="row"><h2>Iluminación</h2><span class="badge" id="nivel">—</span></div>
  <div class="label"><span id="ldr">Luz ambiental</span><b id="destino">—</b></div>
  <div class="bar"><i id="barraLed"></i></div>
  <small id="alertaLuz" class="warn" hidden>ADC en un extremo. Tapa y destapa la LDR. Si la lectura permanece fija, revisa el divisor o activa el brillo de respaldo en Ajustes.</small>
  <div id="controlLuz" hidden class="control">
   <label for="luzManual" class="label">Brillo manual <output id="mValor">0 %</output></label>
   <input type="range" id="luzManual" min="0" max="100" value="0" disabled>
   <div class="actions"><button id="apagar" data-op="3" data-val="0" disabled>Apagar</button><button id="encender" data-op="3" data-val="60" disabled>Fijar al 60 %</button></div>
  </div>
  <p id="ayudaLed">PWM en GPIO 14. El porcentaje indica la señal solicitada al MOSFET.</p>
 </article>
 </div>
 <div class="stack">
 <article>
  <div class="row"><h2>Narraciones</h2><button class="stop" id="parar" data-op="6" disabled><svg><use href="#stop"/></svg>Detener</button></div>
  <div class="readout" id="audioCaja"><b id="audio">Sin lectura del MP3</b><p id="audioInfo">Esperando el estado del módulo.</p></div>
  <div class="tracks" id="pistas"></div>
  <div class="control sub">
   <label class="label" for="vol">Volumen del parlante <output id="vValor">—</output></label>
   <input type="range" id="vol" min="0" max="30" value="15" disabled>
   <small id="volReal">El valor se envía al soltar el control.</small>
  </div>
  <p id="consejo"></p>
 </article>
 <article><div class="row"><h2>Registro</h2><span class="badge" id="sdEstado">—</span></div>
  <div class="row"><p id="hora">Hora de Puno pendiente</p><button id="sync" data-op="1" disabled>Sincronizar</button></div>
  <small id="resumenSd"></small>
 </article>
 </div>
 </div>
</section>
<section id="metricas" hidden>
 <div class="row"><h2>Desde el encendido</h2><a href="/metricas.csv" id="csv" class="solid" download="PUNO_V4.CSV" aria-disabled="true"><svg viewBox="0 0 24 24"><path d="M12 3v12m-5-5 5 5 5-5M4 15v5h16v-5"/></svg>CSV</a></div>
 <article class="mini">
 <div><small>Visitas cerradas</small><strong id="fin">—</strong></div>
 <div><small>Estancia media</small><strong id="media">—</strong></div>
 <div><small>Tiempo con luz</small><strong id="tiempoLed">—</strong></div>
 </article>
 <div class="grid">
 <article><h2>Selecciones de audio</h2><p>Órdenes automáticas y de visitantes. Las pruebas manuales se cuentan aparte.</p>
 <div id="idiomas" class="stack"></div>
 <small>El MP3 puede confirmar actividad o avisar del final. Comprueba el sonido escuchando el parlante.</small></article>
 <div class="stack">
 <article><h2>Últimas visitas</h2><p id="vacio">Las duraciones aparecerán al terminar cada visita.</p><div id="grafico" hidden></div>
 <small>Hasta 12 visitas, en segundos y en orden de llegada. La espera de salida se descuenta de la duración.</small></article>
 <article><h2>Archivo de métricas</h2><dl id="registro"></dl>
 <div class="actions"><button id="muestra" data-op="10" disabled>Registrar muestra</button><button id="montar" data-op="11" disabled>Reconectar SD</button></div>
 <p>El CSV incluye los arranques anteriores. SIN_HORA identifica los eventos previos a la sincronización del reloj.</p></article>
 </div>
 </div>
</section>
<section id="ajustes" hidden>
 <h2>Ajustes de esta sesión</h2>
 <p>Los cambios se aplican en la placa y se restablecen al reiniciar. El cambio de modo cierra la visita actual y detiene el audio.</p>
 <form class="stack" id="form">
 <div class="grid">
  <article>
   <h2>Detección y tiempos</h2><div class="fields" id="tiempos"></div>
   <small>La distancia se cuenta desde el frente del sensor. Durante la espera de salida se conserva la luz. La vuelta del visitante en ese tiempo mantiene la misma visita.</small>
   <p>El primer botón interrumpe la bienvenida. Si pulsas de nuevo el mismo idioma, la pista se detiene. Una pulsación más la inicia desde el comienzo.</p>
  </article>
  <article>
   <div class="row"><h2>Brillo automático</h2><span class="badge" id="adcLive">—</span></div>
   <div class="fields" id="niveles"></div>
   <h3 class="sub">Umbrales del sensor de luz</h3>
   <div class="cuts" id="cortes"></div>
   <small>Usa cuatro valores ADC ascendentes con al menos 100 unidades de diferencia. Al aumentar la luz debe bajar el brillo. Si al tapar el sensor el ADC sube, activa la inversión.</small>
   <div class="checks">
   <label><input id="c14" type="checkbox">Invertir lectura <small>(4095 − ADC)</small></label>
   <label><input id="c15" type="checkbox">Usar 60 % fijo durante la visita</label>
   </div>
  </article>
 </div>
 <div class="actions"><button class="solid" id="aplicar" type="submit" disabled>Aplicar ajustes</button><button id="recargar" type="button" disabled>Recuperar valores de la placa</button></div>
 </form>
</section>
<section id="equipo" hidden>
 <h2>Estado de los módulos</h2>
 <div class="grid">
  <div class="stack">
  <article><div class="row"><h2>VL53L1X</h2><span class="badge" id="tofEstado">—</span></div><dl id="laser"></dl>
  <p id="sensorConsejo"></p><div class="actions"><button id="reiniciar" data-op="8" disabled>Reiniciar sensor</button></div></article>
  <article><h2>Botones físicos</h2><dl id="botones"></dl><small>Se cuentan las pulsaciones aunque el audio esté bloqueado. Cada botón conecta su GPIO a GND.</small></article>
  </div>
  <div class="stack">
  <article><h2>MP3-TF-16P</h2><dl id="uart"></dl>
  <div class="actions"><button id="consultar" data-op="7" disabled>Consultar MP3</button></div>
  <p>Usa la tarjeta del reproductor para los cuatro MP3 y la del HW-125 para las métricas. La consulta no reinicia el reproductor.</p></article>
  <article><h2>ESP32-S3</h2><dl id="esp"></dl>
  <p>El programa detecta el motivo del último reinicio. El voltaje y la corriente se verifican con instrumentos externos.</p></article>
  </div>
 </div>
</section>
<footer><span>Puno-S3 · ESP32-S3 · V4</span><span id="arranque">Panel local sin Internet</span></footer>
</main>
<div id="nota" role="status" aria-live="polite"></div>
<script>
'use strict';
const id=s=>document.getElementById(s), all=s=>Array.from(document.querySelectorAll(s));
const txt=(s,v)=>{const n=id(s);if(n.textContent!==String(v))n.textContent=v};
const nombres=['Español','Inglés','Quechua','Bienvenida'], codigos=['ES','EN','QU','04'];
const amb=['Muy oscuro','Oscuro','Intermedio','Iluminado','Muy iluminado'];
const pc=n=>n+' %', seg=n=>String(Math.round(n)/1000).replace('.',',')+' s';
const dur=n=>n<60?n+' s':n<3600?Math.floor(n/60)+' min '+n%60+' s':Math.floor(n/3600)+' h '+Math.floor(n%3600/60)+' m';
const hace=n=>n<0?'Sin respuesta':n===0?'Ahora':'Hace '+dur(n);
const valor=n=>n<0?'—':n;
const lima=t=>t?new Date((t-18000)*1000).toISOString().slice(0,19).replace('T',' · '):'Sin sincronizar';
const estado=(s,v,advertir=false)=>{txt(s,v);id(s).classList.toggle('warn',!!advertir)};
const barra=(s,n)=>{id(s).style.width=Math.min(100,Math.max(0,n))+'%'};
const elegir=(s,x)=>id(s).setAttribute('aria-pressed',String(!!x));
let datos=null,enLinea=false,ocupada=false,leyendo=false,relojIntentado='',temporizador,tNota,fallas=0,editado=false,configCargada='',revisar=false;
const cambios=new Set();
let versionLlamada=0;
const avisar=(s,error=false)=>{clearTimeout(tNota);txt('nota',s);id('nota').classList.toggle('fallo',error);tNota=setTimeout(()=>txt('nota',''),error?5800:2600)};
const detalle=(s,pares)=>{
 const lista=id(s);
 if(lista.children.length!==pares.length){
  lista.replaceChildren();
  pares.forEach(([k])=>{const f=document.createElement('div'),dt=document.createElement('dt');dt.textContent=k;f.append(dt,document.createElement('dd'));lista.append(f)});
 }
 pares.forEach(([k,v],i)=>{const e=lista.children[i].lastChild;if(e.textContent!==String(v))e.textContent=v});
};
const habilitar=(s,b)=>{id(s).disabled=!(enLinea&&!ocupada&&b)};
const botones=()=>{
 const d=datos||{};
 ['auto','manual','sync','aplicar','recargar','reiniciar'].forEach(s=>habilitar(s,!!datos));
 ['parar','vol'].forEach(s=>habilitar(s,!d.brown));
 ['luzManual','encender','apagar'].forEach(s=>habilitar(s,d.manual&&d.pwm&&!d.brown));
 for(let i=1;i<=4;i++)habilitar('p'+i,d.permiso&&(i!==4||d.manual));
 habilitar('consultar',!d.ocupado&&!d.brown);
 habilitar('muestra',d.servSD&&d.cola<48);habilitar('montar',d.servSD);
 const listo=!!(enLinea&&d.sd&&d.filas&&!ocupada);
 id('csv').setAttribute('aria-disabled',String(!listo));id('csv').tabIndex=listo?0:-1;
};
const campos=[
 ['Distancia máxima (cm)',10,400],['Confirmar presencia (ms)',500,30000],['Esperar salida (ms)',500,120000],['Pausa al cambiar (ms)',300,5000],['Transición de luz (ms)',100,10000],
 ...amb.map(s=>[s+' (%)',1,100]),...[1,2,3,4].map(n=>['Umbral '+n,50,4045])];
campos.forEach(([s,min,max],i)=>{
 const e=document.createElement('label'),input=document.createElement('input');
 input.type='number';input.required=true;input.id='c'+i;input.min=min;input.max=max;input.step=1;input.inputMode='numeric';
 e.textContent=s;e.append(input);id(i<5?'tiempos':i<10?'niveles':'cortes').append(e);
});
nombres.forEach((s,i)=>{
 const num=i+1;
 const boton=document.createElement('button');boton.className='track';boton.id='p'+num;boton.disabled=true;
 boton.dataset.op='5';boton.dataset.val=num;
 boton.innerHTML='<span class="code">'+codigos[i]+'</span><span>'+s+'<small>/mp3/000'+num+'.mp3</small></span><svg aria-hidden="true"><use id="u'+num+'" href="#play"/></svg>';
 id('pistas').append(boton);
 const fila=document.createElement('div');fila.className='lang';
 fila.innerHTML='<div class="label"><b>'+s+'</b><span id="ped'+i+'"></span></div><div class="bar"><i id="barra'+i+'"></i></div><small id="con'+i+'"></small>';
 id('idiomas').append(fila);
});
const cargar=d=>{d.cfg.forEach((x,i)=>{if(i<14)id('c'+i).value=x;else id('c'+i).checked=!!x});editado=false;configCargada=d.cfg.join(',')};
const mostrarAudio=d=>{
 const nom=d.pista?nombres[d.pista-1]+' · ':'';
 const eventos=['En espera','Preparando pista','Orden enviada','Parada solicitada','Pista finalizada','Tarjeta retirada','Error MP3 '+d.error,'Detención informada'];
 let estadoAudio=eventos[d.evento]||'Sin estado';
 let info=d.permiso?'Selecciona una pista.':'Los idiomas se habilitan al confirmar la visita.';
 if(d.mp3===1){estadoAudio='El MP3 informa reproducción';info='Último informe '+hace(d.edadMP3).toLowerCase()+'. Escucha el parlante para verificar el sonido.'}
 else if(d.mp3===2){estadoAudio='El MP3 informa pausa';info='Pulsa Detener para cancelar la pista.'}
 else if(d.pista&&d.sinEstado)info='Sin confirmación del módulo. Si ya terminó y no responde al mismo botón, pulsa Detener y vuelve a elegir.';
 else if(d.pista&&d.mp3===0)info='El último informe del módulo indica que está detenido.';
 else if(d.pista)info=d.evento===1?'Aplicando el volumen y la pausa de cambio.':'Esperando respuesta del módulo.';
 if(d.error>=0||d.evento===5)info='Revisa la tarjeta y los nombres dentro de /mp3 con el equipo apagado.';
 if(d.brown){estadoAudio='Salida bloqueada';info='Revisa la alimentación antes de reiniciar.'}
 txt('audio',nom+estadoAudio);txt('audioInfo',info);
 id('audioCaja').classList.toggle('warn',!!(d.sinEstado||d.error>=0||d.evento===5||d.brown));
 for(let i=1;i<=4;i++){elegir('p'+i,i===d.pista);id('u'+i).setAttribute('href',i===d.pista?'#stop':'#play')}
 if(!cambios.has('vol')){id('vol').value=d.vol;txt('vValor',d.vol+' / 30')}
 txt('volReal',d.leido>=0?'Último volumen informado por el módulo · '+d.leido+'/30':'El módulo aún no confirma el volumen.');
 txt('consejo',d.manual?'El modo manual admite las cuatro pistas sin presencia.':d.fallo?'Respaldo activo por fallo del sensor. Los tres idiomas funcionan sin presencia.':'Pulsar el mismo idioma detiene la pista. Otro idioma interrumpe el audio y comienza tras '+seg(d.cfg[3])+'. La bienvenida es automática.');
};
let historiaAnterior='';
const mostrarMetricas=d=>{
 txt('fin',d.fin);txt('media',d.fin?dur(d.media):'—');txt('tiempoLed',dur(d.ledSeg));
 const max=Math.max(1,...d.pedidos);
 nombres.forEach((s,i)=>{
  txt('ped'+i,d.pedidos[i]+(d.pedidos[i]===1?' orden':' órdenes'));barra('barra'+i,d.pedidos[i]*100/max);
  txt('con'+i,'Confirmadas por el módulo · '+d.confirmados[i]+'   /   Manuales · '+d.pruebas[i]);
 });
 if(historiaAnterior!==d.hist.join(',')){
  historiaAnterior=d.hist.join(',');id('grafico').replaceChildren();
  id('vacio').hidden=!!d.hist.length;id('grafico').hidden=!d.hist.length;
  const limite=Math.max(1,...d.hist);
  d.hist.forEach((x,i)=>{
   const b=document.createElement('div'),t=document.createElement('span');
   b.style.height=(2+x/limite*78)+'%';b.title='Visita '+(d.fin-d.hist.length+i+1)+' · '+x+' s';
   t.textContent=x<1000?x:Math.round(x/60)+'m';b.setAttribute('aria-label',b.title);b.append(t);id('grafico').append(b);
  });
 }
 detalle('registro',[['HW-125',d.sd?'Montado':d.servSD?'Sin tarjeta accesible':'Inactivo'],['Filas de esta sesión',d.filas],['En cola',d.cola+' / 48'],['Descartadas',d.perdidas],['Fallos de tarjeta',d.fallosSD],['Reloj de Puno',lima(d.epoch)]]);
};
const mostrarEquipo=d=>{
 estado('tofEstado',d.fallo?'Fallo':d.i2c===0?'I²C activo':'Reintentando',d.fallo||d.i2c!==0);
 detalle('laser',[['SDA / SCL','GPIO 8 / 9'],['Dirección','0x29'],['Lectura',d.tof],['I²C / rango',valor(d.i2c)+' / '+valor(d.codigo)],['Muestras',d.muestras],['Última muestra',hace(d.edad)],['Intentos de inicio',d.intentos]]);
 txt('sensorConsejo',d.fallo?'Reintento automático cada 4 s. Con el equipo apagado, revisa 3,3 V, GND, SDA y SCL.':'El sensor mide distancia. Un objeto fijo dentro del umbral también puede iniciar una visita.');
 detalle('botones',d.b.map((x,i)=>[['Español','Inglés','OFF'][i]+' · GPIO '+(4+i),(x?'Pulsado':'Libre')+' · '+d.n[i]]));
 detalle('uart',[['RX / TX del ESP','GPIO 16 / 17'],['Última respuesta',hace(d.uart)],['Estado informado',d.mp3<0?'Sin confirmar':['Detenido','En reproducción','En pausa'][d.mp3]],['Pistas detectadas',valor(d.archivos)],['Error de audio',valor(d.error)],['Error de consulta',valor(d.errQ)],['Consulta',d.ocupado?'En curso':'Disponible']]);
 detalle('esp',[['Arranque',d.boot],['Tiempo activo',dur(d.s)],['Clientes Wi-Fi',d.clientes],['LDR · GPIO 1 / 7',valor(d.adc)+' ADC'],['PWM · GPIO 14',d.pwm?pc(d.led)+' · 500 Hz':'Desactivado'],['Último reinicio',d.brown?'Caída de tensión':'Sin aviso de baja tensión']]);
};
const dibujar=d=>{
 const cambia=datos&&datos.boot!==d.boot;
 if(cambia){editado=false;cambios.clear();avisar('Se reinició la placa. Se restauraron sus valores iniciales.')}
 datos=d;enLinea=true;fallas=0;estado('red','En línea');id('sinred').hidden=true;
 const alertas=[];
 if(d.brown)alertas.push('Reinicio por baja tensión. Luz, reproducción y registro bloqueados. Apaga y revisa la fuente y las conexiones.');
 else if(!d.pwm)alertas.push('PWM inactivo. Comprueba el GPIO 14 y el soporte LEDC.');
 if(d.fallo)alertas.push('Sin mediciones del VL53L1X. Siguen disponibles los botones. Reintento automático.');
 if(d.perdidas)alertas.push('Hay '+d.perdidas+' registros descartados. Revisa el HW-125.');
 id('aviso').hidden=!alertas.length;txt('aviso',alertas.join(' '));
 elegir('manual',d.manual);elegir('auto',!d.manual);
 const c=d.cfg;
 txt('regla',d.manual?'Prueba libre de audio y luz · sin contar visitas':'Hasta '+c[0]+' cm · entrada '+seg(c[1])+' · salida '+seg(c[2]));
 txt('distancia',d.mm>0?String(d.mm/10).replace('.',','):'—');
 const fase=['En espera','Confirmando presencia','Visita activa','Esperando el regreso'];
 const info=[d.mm>0?'Fuera de la zona de activación.':d.tof,seg(Math.floor(d.avance/100)*100)+' de '+seg(c[1]),'Permanencia · '+dur(d.dur),'Cierre en '+seg(Math.max(0,Math.ceil((c[2]-d.avance)/100)*100))];
 txt('presencia',d.manual?'Control manual':d.fallo?'Sensor sin datos':fase[d.fase]);
 txt('detalle',d.manual?'Detección automática en pausa.':d.fallo?d.tof:info[d.fase]);
 barra('progreso',d.manual||d.fallo?0:[0,d.avance*100/c[1],100,100-d.avance*100/c[2]][d.fase]);
 txt('visitas',d.visitas);txt('brillo',pc(d.led));txt('volumen',d.vol+'/30');
 estado('nivel',d.luz<0?'Sin lectura':amb[d.nivel],d.luz<0);
 txt('ldr','ADC filtrado · '+valor(d.luz));txt('destino','Objetivo '+pc(d.objetivo));
 barra('barraLed',d.led);id('controlLuz').hidden=!d.manual;
 if(!cambios.has('luzManual')){id('luzManual').value=d.ledManual;txt('mValor',pc(d.ledManual))}
 txt('ayudaLed',(d.manual?'Control por el panel. ':d.reserva?'Brillo de respaldo al 60 %. ':'Transición de '+seg(c[4])+'. ')+'El porcentaje indica la señal PWM solicitada al MOSFET.');
 id('alertaLuz').hidden=d.adc!==0&&d.adc!==4095;txt('adcLive','ADC '+valor(d.luz));txt('hora',d.epoch?lima(d.epoch):'Hora pendiente');
 estado('sdEstado',d.sd?'SD activa':d.servSD?'SD pendiente':'SD inactiva',!d.sd);
 txt('resumenSd',d.filas+' filas guardadas · '+d.cola+' en cola · '+d.perdidas+' descartadas');
 txt('arranque','Sesión '+d.boot+' · '+dur(d.s));
 if(!editado&&configCargada!==d.cfg.join(','))cargar(d);
 mostrarAudio(d);mostrarMetricas(d);mostrarEquipo(d);botones();
};
const desconectar=()=>{
 enLinea=false;estado('red','Sin conexión',true);id('sinred').hidden=false;
 txt('distancia','—');txt('presencia','Datos detenidos');txt('detalle','Esperando conexión.');barra('progreso',0);
 txt('audio','Sin datos recientes');txt('audioInfo','Comprueba la red Puno-S3.');
 txt('hora','Sin datos recientes');txt('regla','Valores anteriores sin actualizar');
 botones();
};
const llamar=async params=>{
 const abort=new AbortController(),limite=setTimeout(()=>abort.abort(),3500);
 try{
  const opt={method:params?'POST':'GET',cache:'no-store',signal:abort.signal};
  if(params){opt.headers={'X-Puno-S3':'control','Content-Type':'application/x-www-form-urlencoded'};opt.body=new URLSearchParams(params).toString()}
  const r=await fetch(params?'/accion':'/estado',opt);
  if(!r.ok){const e=new Error(await r.text());e.http=r.status;throw e}
  return params?await r.text():await r.json();
 }finally{clearTimeout(limite)}
};
const programar=t=>{clearTimeout(temporizador);temporizador=setTimeout(refrescar,t)};
const enviar=async (op,valor,ajustes)=>{
 if(!enLinea||ocupada)return;
 ocupada=true;versionLlamada++;botones();clearTimeout(temporizador);
 const params=Object.assign({op},ajustes||{});
 if(op===1)valor=Math.floor(Date.now()/1000);
 if(valor!==undefined)params.valor=valor;
 try{
  const r=await llamar(params);
  if(op===9){editado=false;configCargada=''}
  avisar(r);
 }catch(e){
  avisar(e.http?e.message:'Sin confirmación. Verifica el estado antes de repetir la orden.',true);
  if(!e.http)desconectar();
 }finally{
  if(op===3)cambios.delete('luzManual');
  if(op===4)cambios.delete('vol');
  ocupada=false;botones();programar(100);
 }
};
const refrescar=async()=>{
 if(ocupada||leyendo){revisar=true;return}
 leyendo=true;revisar=false;const version=versionLlamada;
 let sync=false;
 try{
  const d=await llamar();
  if(d.v!==4||!Array.isArray(d.cfg)||d.cfg.length!==16)throw Error('Versión');
  if(!ocupada&&version===versionLlamada){
   dibujar(d);
   if(!d.epoch&&relojIntentado!==d.boot){relojIntentado=d.boot;sync=true}
  }
 }catch(e){if(++fallas>=2||!datos)desconectar();else estado('red','Reconectando',true)}
 finally{
  leyendo=false;
  if(sync&&!ocupada)await enviar(1);
  else if(!ocupada)programar((revisar||version!==versionLlamada)?100:document.hidden?3500:enLinea?650:1600);
 }
};
all('[data-tab]').forEach(b=>b.addEventListener('click',()=>{
 all('[data-tab]').forEach(k=>{const activo=k===b;id(k.dataset.tab).hidden=!activo;k.setAttribute('aria-current',activo?'page':'false')});
}));
all('[data-op]').forEach(b=>b.addEventListener('click',()=>enviar(Number(b.dataset.op),b.dataset.val)));
for(const s of ['vol','luzManual']){
 const el=id(s);
 el.addEventListener('input',()=>{cambios.add(s);txt(s==='vol'?'vValor':'mValor',s==='vol'?el.value+' / 30':pc(el.value))});
 el.addEventListener('change',()=>{if(!ocupada&&enLinea)enviar(s==='vol'?4:3,el.value);else cambios.delete(s)});
 el.addEventListener('pointercancel',()=>cambios.delete(s));
}
id('csv').addEventListener('click',e=>{if(id('csv').getAttribute('aria-disabled')==='true')e.preventDefault()});
id('form').addEventListener('input',()=>editado=true);
id('recargar').addEventListener('click',()=>{if(datos)cargar(datos)});
id('form').addEventListener('submit',e=>{
 e.preventDefault();
 const p={};
 for(let i=0;i<16;i++){
  const v=i<14?Number(id('c'+i).value):Number(id('c'+i).checked);
  if(i>5&&i<10&&v>p['c'+(i-1)])return avisar('Ordena los brillos de mayor a menor.',true);
  if(i>10&&i<14&&v-p['c'+(i-1)]<100)return avisar('Separa los umbrales al menos 100 unidades y ordénalos de menor a mayor.',true);
  p['c'+i]=v;
 }
 enviar(9,undefined,p);
});
document.addEventListener('visibilitychange',()=>{if(!document.hidden)programar(1)});
window.addEventListener('pageshow',()=>programar(1));
refrescar();
</script>
</body>
</html>
)PUNOS3";
