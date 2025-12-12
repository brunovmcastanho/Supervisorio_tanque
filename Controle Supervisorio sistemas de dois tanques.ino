/*
 * Controle PID: Sensor MPX5050DP -> PWM (Bomba) + Leitura de Vazão (YF-S201)
 * + WEB SERVER PARA MONITORAMENTO E AJUSTE
 *
 * Hardware Necessário:
 * - Sensor Pressão: MPX5050DP (5V) no Pino A0 (via divisor de tensão)
 * - Sensor Vazão: YF-S201 (5V) no Pino D2 (GPIO 4)
 * - Atuador: Bomba/Motor via Driver no Pino D5 (GPIO 14)
 * - ESP8266 (NodeMCU/Wemos)
 */

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <PID_v1.h>  // Biblioteca PID: https://github.com/br3ttb/Arduino-PID-Library

// --- 1. Credenciais Wi-Fi ---
const char* ssid = "Super";
const char* password = "12345678";

// --- 2. Configuração Web Server ---
ESP8266WebServer server(80);

// Página HTML armazenada na memória FLASH (PROGMEM)
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE HTML><html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Monitor PID ESP8266</title>
  <style>
    body { font-family: Arial; text-align: center; margin:0px auto; padding-top: 30px; background-color: #f4f4f4; }
    .card { background: white; max-width: 400px; margin: 10px auto; padding: 20px; border-radius: 10px; box-shadow: 0 4px 8px 0 rgba(0,0,0,0.2); }
    h2 { color: #007BFF; }
    .value { color: #d63384; font-weight: bold; font-size: 1.5rem; }
    .label { font-size: 1.0rem; color: #555; }
    input[type=number] { width: 80px; padding: 5px; margin: 5px; }
    button { background-color: #007BFF; color: white; border: none; padding: 8px 16px; border-radius: 4px; cursor: pointer; }
    button:hover { background-color: #0056b3; }
  </style>
</head>
<body>
  <h2>Monitoramento PID & Vazao</h2>
  
  <div class="card">
    <p><span class="label">Pressao Atual:</span> <br><span id="pressao" class="value">0</span> kPa</p>
    <p><span class="label">Vazao:</span> <br><span id="vazao" class="value">0</span> L/min</p>
    <p><span class="label">Saida PWM:</span> <br><span id="pwm" class="value">0</span> (0-255)</p>
  </div>

  <div class="card">
    <h3>Ajustes</h3>
    <form action="/set" target="hidden-frame">
      Setpoint (kPa): <input type="number" step="0.1" name="setpoint" id="setpointVal"><br>
      Kp: <input type="number" step="0.01" name="kp" id="kpVal"><br>
      Ki: <input type="number" step="0.01" name="ki" id="kiVal"><br>
      Kd: <input type="number" step="0.01" name="kd" id="kdVal"><br>
      <button type="submit">Atualizar Parametros</button>
    </form>
  </div>
  
  <!-- Iframe oculto para enviar formulario sem recarregar pagina -->
  <iframe name="hidden-frame" style="display:none;"></iframe>

<script>
// Atualiza os dados a cada 1 segundo
setInterval(function ( ) {
  fetch("/data").then(response => response.json()).then(json => {
    document.getElementById("pressao").innerHTML = json.pressao;
    document.getElementById("vazao").innerHTML = json.vazao;
    document.getElementById("pwm").innerHTML = json.pwm;
    
    // Atualiza os campos de input apenas se nao estiverem em foco (para nao atrapalhar digitacao)
    if(document.activeElement.tagName !== "INPUT"){
        document.getElementById("setpointVal").value = json.setpoint;
        document.getElementById("kpVal").value = json.kp;
        document.getElementById("kiVal").value = json.ki;
        document.getElementById("kdVal").value = json.kd;
    }
  });
}, 1000);
</script>
</body>
</html>
)rawliteral";

// --- Configurações de Hardware ---
const int SENSOR_PIN = A0;      // Sensor de Pressão (ADC)
const int PWM_PIN = 14;         // D5 no NodeMCU (Bomba)
const int FLOW_SENSOR_PIN = 4;  // D2 no NodeMCU (Sensor de Vazão) - GPIO 4

// --- Variáveis do Sensor de Vazão (YF-S201) ---
volatile long pulseCount = 0;   
unsigned long oldTime = 0;
float flowRate = 0.0;           
const float flowCalibrationFactor = 7.5; 

// --- Configurações do PWM ---
const int PWM_FREQ = 1000;  
const int PWM_RES = 255;    

// --- Configurações do Divisor de Tensão (Pressão) ---
const float R1 = 1800.0;
const float R2 = 3300.0;
const float V_REF_ESP = 3.3;

// --- Configurações do Sensor MPX5050 ---
float tensaoSensor = 0;
const float V_MIN_SENSOR = 0.2;
const float V_MAX_SENSOR = 4.7;
const float P_MAX_KPA = 50.0;

// --- Configurações do PID ---
double setpoint = 2.7;      // Pressão desejada em kPa
double input = 0;            // Pressão atual lida
double output = 0;           // Saída do PID (0-255)

// Parâmetros PID
double Kp = 1600.0;   
double Ki = 0.0;    
double Kd = 0.0;    

// Cria objeto PID
PID myPID(&input, &output, &setpoint, Kp, Ki, Kd, REVERSE);

// --- Filtro de Média Móvel (Pressão) ---
const int NUM_SAMPLES = 20;
float samples[NUM_SAMPLES];
int sampleIndex = 0;

// Variáveis globais de String
String inputString = "";
boolean stringComplete = false;

// --- Protótipos das Funções ---
void ICACHE_RAM_ATTR pulseCounter();
float lerPressao();
void processarComando(String comando);
void verificarSerial();

// --- Rotina de Interrupção (ISR) ---
void ICACHE_RAM_ATTR pulseCounter() {
  pulseCount++;
}

// --- Handlers do Web Server ---

// 1. Serve a página principal
void handleRoot() {
  server.send(200, "text/html", index_html);
}

// 2. Envia dados JSON para o Javascript
void handleData() {
  String json = "{";
  json += "\"pressao\":\"" + String(input, 2) + "\",";
  json += "\"vazao\":\"" + String(flowRate, 2) + "\",";
  json += "\"pwm\":\"" + String((int)output) + "\",";
  json += "\"setpoint\":\"" + String(setpoint, 2) + "\",";
  json += "\"kp\":\"" + String(Kp, 2) + "\",";
  json += "\"ki\":\"" + String(Ki, 2) + "\",";
  json += "\"kd\":\"" + String(Kd, 2) + "\"";
  json += "}";
  server.send(200, "application/json", json);
}

// 3. Recebe atualizações do formulário HTML
void handleSet() {
  if (server.hasArg("setpoint")) setpoint = server.arg("setpoint").toFloat();
  if (server.hasArg("kp")) Kp = server.arg("kp").toFloat();
  if (server.hasArg("ki")) Ki = server.arg("ki").toFloat();
  if (server.hasArg("kd")) Kd = server.arg("kd").toFloat();

  // Atualiza tunings do PID
  myPID.SetTunings(Kp, Ki, Kd);
  
  server.send(200, "text/plain", "OK");
  Serial.println("Parametros atualizados via Web!");
}


void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.print("Conectando-se a rede: ");
  Serial.println(ssid);

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("");
  Serial.println("Wi-Fi conectado com sucesso!");
  Serial.print("Endereço IP para acessar a pagina: http://");
  Serial.println(WiFi.localIP());

  // --- Inicializa Web Server ---
  server.on("/", handleRoot);
  server.on("/data", handleData); // Endpoint para ler dados
  server.on("/set", handleSet);   // Endpoint para salvar dados
  server.begin();
  Serial.println("Servidor HTTP iniciado");

  inputString.reserve(50);
  
  // Configura PWM
  analogWriteFreq(PWM_FREQ);
  pinMode(PWM_PIN, OUTPUT);
  
  // Configura Sensor Pressão
  pinMode(SENSOR_PIN, INPUT);

  // Configura Sensor de Vazão
  pinMode(FLOW_SENSOR_PIN, INPUT_PULLUP); 
  attachInterrupt(digitalPinToInterrupt(FLOW_SENSOR_PIN), pulseCounter, FALLING);

  // Inicializa array de amostras
  for(int i = 0; i < NUM_SAMPLES; i++) {
    samples[i] = 0;
  }

  // Configura PID
  myPID.SetMode(AUTOMATIC);
  myPID.SetOutputLimits(0, 180); // Limite PWM
  myPID.SetSampleTime(100);      // Atualiza PID a cada 100ms
}

void loop() {
  // 1. Mantém o servidor Web ativo
  server.handleClient();

  // 2. Verifica Serial (Substituto do serialEvent)
  verificarSerial();

  if (stringComplete) {
    processarComando(inputString);
    inputString = "";
    stringComplete = false;
  }

  // 3. Lógica do PID
  // Nota: PID Library gerencia o tempo internamente com SetSampleTime
  float pressao = lerPressao();
  input = pressao;
  myPID.Compute();
  
  // Segurança extra PWM
  if(output >= 179){
    output = 255; // Garante maximo se estourar limite suave
  }
  analogWrite(PWM_PIN, (int)output);

  // 4. Lógica da Vazão (A cada 500ms aprox)
  if((millis() - oldTime) > 500) { 
    long pulsosNesteSegundo = pulseCount;
    
    // Calcula Vazão
    flowRate = ((500.0 / (millis() - oldTime)) * pulsosNesteSegundo) / flowCalibrationFactor;
    
    oldTime = millis();
    pulseCount = 0;
    
    // Debug na Serial (Reduzido para não travar o WebServer)
    // Serial.print("P: "); Serial.print(input);
    // Serial.print(" | PWM: "); Serial.println((int)output);
  }
  
  // Pequeno delay para estabilidade do WiFi no ESP8266
  delay(1); 
}

// --- Funções Auxiliares ---

float lerPressao() {
  int valorADC = analogRead(SENSOR_PIN);
  
  samples[sampleIndex] = valorADC;
  sampleIndex = (sampleIndex + 1) % NUM_SAMPLES;
  
  float soma = 0;
  for(int i = 0; i < NUM_SAMPLES; i++) {
    soma += samples[i];
  }
  float valorMedio = soma / NUM_SAMPLES;
  
  float tensaoNoPino = (valorMedio / 1023.0) * V_REF_ESP;
  tensaoSensor = tensaoNoPino * ((R1 + R2) / R2);
  
  float pressao = (tensaoSensor - V_MIN_SENSOR) * (P_MAX_KPA / (V_MAX_SENSOR - V_MIN_SENSOR));
  
  if (pressao < 0) pressao = 0;
  if (pressao > P_MAX_KPA) pressao = P_MAX_KPA;
  
  return pressao;
}

// Serial manual para ESP8266
void verificarSerial() {
  while (Serial.available()) {
    char inChar = (char)Serial.read();
    if (inChar == '\n') {
      stringComplete = true;
    } else {
      inputString += inChar;
    }
  }
}

void processarComando(String comando) {
  comando.trim();
  int espaco = comando.indexOf(' ');
  
  // Se for apenas comando simples sem valor
  if (comando == "mostrar" || comando == "show") {
    Serial.println("=== PID Web + Serial ===");
    Serial.print("Kp: "); Serial.println(Kp, 4);
    Serial.print("Ki: "); Serial.println(Ki, 4);
    Serial.print("Kd: "); Serial.println(Kd, 4);
    Serial.print("Setpoint: "); Serial.println(setpoint, 2);
    return;
  }

  if (espaco == -1) return; // Comando inválido
  
  String parametro = comando.substring(0, espaco);
  String valorStr = comando.substring(espaco + 1);
  float valor = valorStr.toFloat();
  
  parametro.toLowerCase();
  
  if (parametro == "kp") Kp = valor;
  else if (parametro == "ki") Ki = valor;
  else if (parametro == "kd") Kd = valor;
  else if (parametro == "sp" || parametro == "setpoint") setpoint = valor;
  
  // Atualiza a biblioteca PID imediatamente
  myPID.SetTunings(Kp, Ki, Kd);
  
  Serial.print("Comando recebido: ");
  Serial.print(parametro);
  Serial.print(" -> ");
  Serial.println(valor);
}