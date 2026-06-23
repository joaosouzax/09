// Sistema de Monitoramento de Tubulação Industrial

// Compatível com Arduino Mega ou ESP32



#include <Wire.h>

#include <LiquidCrystal_I2C.h>

#include <EEPROM.h>



// ============== CONFIGURAÇÃO DE PINOS ==============

// Sensores Analógicos

#define PIN_PRESSAO_1     A0

#define PIN_PRESSAO_2     A1

#define PIN_TEMPERATURA_1 A2

#define PIN_TEMPERATURA_2 A3

#define PIN_VAZAO         A4



// Fotocélulas (Digitais)

#define PIN_FOTOCELULA_1  2   // Interrupção externa

#define PIN_FOTOCELULA_2  3   // Interrupção externa

#define PIN_FOTOCELULA_3  4

#define PIN_FOTOCELULA_4  5



// Saídas

#define PIN_RELE_BOMBA    6

#define PIN_RELE_VALVULA  7

#define PIN_BUZZER        8

#define PIN_LED_OK        9

#define PIN_LED_ALERTA    10

#define PIN_LED_CRITICO   11



// ============== CONSTANTES DO SISTEMA ==============

// Limites de operação

const float PRESSAO_MIN = 2.0;      // bar

const float PRESSAO_MAX = 10.0;     // bar

const float PRESSAO_CRITICA = 12.0; // bar



const float TEMP_MIN = 5.0;         // °C

const float TEMP_MAX = 80.0;        // °C

const float TEMP_CRITICA = 95.0;    // °C



const float VAZAO_MIN = 10.0;       // L/min

const float VAZAO_MAX = 500.0;      // L/min



// Calibração dos sensores (ajustar conforme hardware)

const float PRESSAO_ESCALA = 15.0 / 1023.0;    // 0-15 bar para 0-5V

const float TEMP_ESCALA = 150.0 / 1023.0;      // 0-150°C para 0-5V

const float VAZAO_ESCALA = 600.0 / 1023.0;     // 0-600 L/min



// Temporização

const unsigned long INTERVALO_LEITURA = 100;    // ms

const unsigned long INTERVALO_DISPLAY = 500;    // ms

const unsigned long INTERVALO_LOG = 5000;       // ms

const unsigned long TIMEOUT_FOTOCELULA = 30000; // ms



// ============== ESTRUTURAS DE DADOS ==============

enum EstadoSistema {

    ESTADO_OK,

    ESTADO_ALERTA,

    ESTADO_CRITICO,

    ESTADO_EMERGENCIA

};



enum TipoAlarme {

    ALARME_NENHUM,

    ALARME_PRESSAO_ALTA,

    ALARME_PRESSAO_BAIXA,

    ALARME_TEMPERATURA_ALTA,

    ALARME_VAZAO_BAIXA,

    ALARME_VAZAO_ALTA,

    ALARME_OBSTRUCAO,

    ALARME_VAZAMENTO

};



struct DadosSensor {

    float pressao1;

    float pressao2;

    float temperatura1;

    float temperatura2;

    float vazao;

    bool fotocelula[4];

    unsigned long ultimaDeteccao[4];

};



struct ConfiguracaoSistema {

    float limitesPressao[2];    // [min, max]

    float limitesTemp[2];       // [min, max]

    float limitesVazao[2];      // [min, max]

    bool alarmeAtivo;

    bool bombaAtiva;

    bool valvulaAberta;

};



// ============== VARIÁVEIS GLOBAIS ==============

LiquidCrystal_I2C lcd(0x27, 20, 4);



DadosSensor dados;

ConfiguracaoSistema config;

EstadoSistema estadoAtual = ESTADO_OK;

TipoAlarme alarmeAtivo = ALARME_NENHUM;



volatile unsigned long pulsosFotocelula1 = 0;

volatile unsigned long pulsosFotocelula2 = 0;



unsigned long ultimaLeitura = 0;

unsigned long ultimoDisplay = 0;

unsigned long ultimoLog = 0;



// Buffer circular para histórico

#define TAMANHO_HISTORICO 60

float historicoPressao[TAMANHO_HISTORICO];

float historicoTemp[TAMANHO_HISTORICO];

int indiceHistorico = 0;



// ============== FUNÇÕES DE INTERRUPÇÃO ==============

void IRAM_ATTR isrFotocelula1() {

    pulsosFotocelula1++;

    dados.ultimaDeteccao[0] = millis();

}



void IRAM_ATTR isrFotocelula2() {

    pulsosFotocelula2++;

    dados.ultimaDeteccao[1] = millis();

}



// ============== CLASSE PRINCIPAL DO SISTEMA ==============

class MonitorTubulacao {

private:

    // Filtro média móvel para suavizar leituras

    float filtroMediaMovel(float novoValor, float* buffer, int tamanho, int* indice) {

        buffer[*indice] = novoValor;

        *indice = (*indice + 1) % tamanho;

        

        float soma = 0;

        for (int i = 0; i < tamanho; i++) {

            soma += buffer[i];

        }

        return soma / tamanho;

    }

    

    // Detecção de tendência (derivada)

    float calcularTendencia(float* historico, int tamanho) {

        if (tamanho < 2) return 0;

        

        float somaX = 0, somaY = 0, somaXY = 0, somaX2 = 0;

        for (int i = 0; i < tamanho; i++) {

            somaX += i;

            somaY += historico[i];

            somaXY += i * historico[i];

            somaX2 += i * i;

        }

        

        float n = tamanho;

        return (n * somaXY - somaX * somaY) / (n * somaX2 - somaX * somaX);

    }



public:

    void inicializar() {

        // Configurar pinos

        pinMode(PIN_PRESSAO_1, INPUT);

        pinMode(PIN_PRESSAO_2, INPUT);

        pinMode(PIN_TEMPERATURA_1, INPUT);

        pinMode(PIN_TEMPERATURA_2, INPUT);

        pinMode(PIN_VAZAO, INPUT);

        

        pinMode(PIN_FOTOCELULA_1, INPUT_PULLUP);

        pinMode(PIN_FOTOCELULA_2, INPUT_PULLUP);

        pinMode(PIN_FOTOCELULA_3, INPUT_PULLUP);

        pinMode(PIN_FOTOCELULA_4, INPUT_PULLUP);

        

        pinMode(PIN_RELE_BOMBA, OUTPUT);

        pinMode(PIN_RELE_VALVULA, OUTPUT);

        pinMode(PIN_BUZZER, OUTPUT);

        pinMode(PIN_LED_OK, OUTPUT);

        pinMode(PIN_LED_ALERTA, OUTPUT);

        pinMode(PIN_LED_CRITICO, OUTPUT);

        

        // Configurar interrupções para fotocélulas

        attachInterrupt(digitalPinToInterrupt(PIN_FOTOCELULA_1), isrFotocelula1, FALLING);

        attachInterrupt(digitalPinToInterrupt(PIN_FOTOCELULA_2), isrFotocelula2, FALLING);

        

        // Inicializar LCD

        lcd.init();

        lcd.backlight();

        lcd.clear();

        lcd.setCursor(0, 0);

        lcd.print("Sistema Monitor");

        lcd.setCursor(0, 1);

        lcd.print("Tubulacao v2.0");

        

        // Carregar configuração da EEPROM

        carregarConfiguracao();

        

        // Estados iniciais

        digitalWrite(PIN_LED_OK, HIGH);

        digitalWrite(PIN_RELE_VALVULA, HIGH);  // Válvula aberta

        

        delay(2000);

        lcd.clear();

    }

    

    void lerSensores() {

        // Leitura analógica com conversão

        int rawPressao1 = analogRead(PIN_PRESSAO_1);

        int rawPressao2 = analogRead(PIN_PRESSAO_2);

        int rawTemp1 = analogRead(PIN_TEMPERATURA_1);

        int rawTemp2 = analogRead(PIN_TEMPERATURA_2);

        int rawVazao = analogRead(PIN_VAZAO);

        

        // Conversão para unidades reais

        dados.pressao1 = rawPressao1 * PRESSAO_ESCALA;

        dados.pressao2 = rawPressao2 * PRESSAO_ESCALA;

        dados.temperatura1 = rawTemp1 * TEMP_ESCALA - 40; // Offset para sensor

        dados.temperatura2 = rawTemp2 * TEMP_ESCALA - 40;

        dados.vazao = rawVazao * VAZAO_ESCALA;

        

        // Leitura fotocélulas

        dados.fotocelula[0] = !digitalRead(PIN_FOTOCELULA_1); // Ativo baixo

        dados.fotocelula[1] = !digitalRead(PIN_FOTOCELULA_2);

        dados.fotocelula[2] = !digitalRead(PIN_FOTOCELULA_3);

        dados.fotocelula[3] = !digitalRead(PIN_FOTOCELULA_4);

        

        // Atualizar timestamp das fotocélulas

        unsigned long agora = millis();

        for (int i = 2; i < 4; i++) {

            if (dados.fotocelula[i]) {

                dados.ultimaDeteccao[i] = agora;

            }

        }

        

        // Armazenar no histórico

        historicoPressao[indiceHistorico] = (dados.pressao1 + dados.pressao2) / 2;

        historicoTemp[indiceHistorico] = (dados.temperatura1 + dados.temperatura2) / 2;

        indiceHistorico = (indiceHistorico + 1) % TAMANHO_HISTORICO;

    }

    

    EstadoSistema analisarDados() {

        alarmeAtivo = ALARME_NENHUM;

        EstadoSistema novoEstado = ESTADO_OK;

        

        float pressaoMedia = (dados.pressao1 + dados.pressao2) / 2;

        float tempMedia = (dados.temperatura1 + dados.temperatura2) / 2;

        float diffPressao = abs(dados.pressao1 - dados.pressao2);

        

        // Verificar pressão

        if (pressaoMedia >= PRESSAO_CRITICA || pressaoMedia < PRESSAO_MIN * 0.5) {

            alarmeAtivo = pressaoMedia >= PRESSAO_CRITICA ? ALARME_PRESSAO_ALTA : ALARME_PRESSAO_BAIXA;

            novoEstado = ESTADO_CRITICO;

        } else if (pressaoMedia > PRESSAO_MAX || pressaoMedia < PRESSAO_MIN) {

            alarmeAtivo = pressaoMedia > PRESSAO_MAX ? ALARME_PRESSAO_ALTA : ALARME_PRESSAO_BAIXA;

            novoEstado = max(novoEstado, ESTADO_ALERTA);

        }

        

        // Verificar temperatura

        if (tempMedia >= TEMP_CRITICA) {

            alarmeAtivo = ALARME_TEMPERATURA_ALTA;

            novoEstado = ESTADO_CRITICO;

        } else if (tempMedia > TEMP_MAX) {

            alarmeAtivo = ALARME_TEMPERATURA_ALTA;

            novoEstado = max(novoEstado, ESTADO_ALERTA);

        }

        

        // Verificar vazão

        if (dados.vazao < VAZAO_MIN && config.bombaAtiva) {

            alarmeAtivo = ALARME_VAZAO_BAIXA;

            novoEstado = max(novoEstado, ESTADO_ALERTA);

        } else if (dados.vazao > VAZAO_MAX) {

            alarmeAtivo = ALARME_VAZAO_ALTA;

            novoEstado = max(novoEstado, ESTADO_ALERTA);

        }

        

        // Verificar diferença de pressão (possível obstrução)

        if (diffPressao > 2.0 && config.bombaAtiva) {

            alarmeAtivo = ALARME_OBSTRUCAO;

            novoEstado = max(novoEstado, ESTADO_ALERTA);

        }

        

        // Verificar fotocélulas (detecção de vazamento/obstrução)

        if (verificarVazamento()) {

            alarmeAtivo = ALARME_VAZAMENTO;

            novoEstado = ESTADO_CRITICO;

        }

        

        // Análise preditiva - tendência de aumento

        float tendenciaPressao = calcularTendencia(historicoPressao, TAMANHO_HISTORICO);

        float tendenciaTemp = calcularTendencia(historicoTemp, TAMANHO_HISTORICO);

        

        if (tendenciaPressao > 0.1 && pressaoMedia > PRESSAO_MAX * 0.8) {

            novoEstado = max(novoEstado, ESTADO_ALERTA);

        }

        if (tendenciaTemp > 0.2 && tempMedia > TEMP_MAX * 0.8) {

            novoEstado = max(novoEstado, ESTADO_ALERTA);

        }

        

        return novoEstado;

    }

    

    bool verificarVazamento() {

        // Lógica: se fotocélulas de passagem detectam mas vazão é baixa,

        // ou se fotocélulas de nível detectam acúmulo inesperado

        

        unsigned long agora = millis();

        

        // Verifica se há detecção nas fotocélulas de monitoramento externo

        // (posicionadas para detectar gotejamento/acúmulo)

        if (dados.fotocelula[2] || dados.fotocelula[3]) {

            // Detecção de líquido onde não deveria haver

            return true;

        }

        

        // Verifica inconsistência entre vazão e detecção de passagem

        if (config.bombaAtiva && dados.vazao > VAZAO_MIN) {

            // Se há vazão mas fotocélulas de fluxo não detectam passagem

            unsigned long tempoSemDeteccao1 = agora - dados.ultimaDeteccao[0];

            unsigned long tempoSemDeteccao2 = agora - dados.ultimaDeteccao[1];

            

            if (tempoSemDeteccao1 > TIMEOUT_FOTOCELULA && 

                tempoSemDeteccao2 > TIMEOUT_FOTOCELULA) {

                // Possível vazamento antes dos sensores de fluxo

                return true;

            }

        }

        

        return false;

    }

    

    void executarAcoes() {

        // Atualizar LEDs

        digitalWrite(PIN_LED_OK, estadoAtual == ESTADO_OK);

        digitalWrite(PIN_LED_ALERTA, estadoAtual == ESTADO_ALERTA);

        digitalWrite(PIN_LED_CRITICO, estadoAtual >= ESTADO_CRITICO);

        

        // Ações baseadas no estado

        switch (estadoAtual) {

            case ESTADO_OK:

                config.bombaAtiva = true;

                config.valvulaAberta = true;

                noTone(PIN_BUZZER);

                break;

                

            case ESTADO_ALERTA:

                // Alerta sonoro intermitente

                if ((millis() / 500) % 2) {

                    tone(PIN_BUZZER, 2000);

                } else {

                    noTone(PIN_BUZZER);

                }

                break;

                

            case ESTADO_CRITICO:

            case ESTADO_EMERGENCIA:

                // Ações de emergência

                if (alarmeAtivo == ALARME_PRESSAO_ALTA || 

                    alarmeAtivo == ALARME_VAZAMENTO) {

                    // Desligar bomba e abrir válvula de alívio

                    config.bombaAtiva = false;

                    config.valvulaAberta = true;

                }

                

                if (alarmeAtivo == ALARME_TEMPERATURA_ALTA) {

                    // Manter circulação mas reduzir operação

                    config.bombaAtiva = true;

                }

                

                // Alarme sonoro contínuo

                tone(PIN_BUZZER, 3000);

                break;

        }

        

        // Aplicar estados aos relés

        digitalWrite(PIN_RELE_BOMBA, config.bombaAtiva);

        digitalWrite(PIN_RELE_VALVULA, config.valvulaAberta);

    }

    

    void atualizarDisplay() {

        lcd.setCursor(0, 0);

        lcd.print("P:");

        lcd.print(dados.pressao1, 1);

        lcd.print("/");

        lcd.print(dados.pressao2, 1);

        lcd.print("bar ");

        

        lcd.setCursor(0, 1);

        lcd.print("T:");

        lcd.print(dados.temperatura1, 0);

        lcd.print("/");

        lcd.print(dados.temperatura2, 0);

        lcd.print((char)223);  // Símbolo de grau

        lcd.print("C   ");

        

        lcd.setCursor(0, 2);

        lcd.print("Vazao:");

        lcd.print(dados.vazao, 0);

        lcd.print(" L/min  ");

        

        lcd.setCursor(0, 3);

        switch (estadoAtual) {

            case ESTADO_OK:

                lcd.print("Status: NORMAL      ");

                break;

            case ESTADO_ALERTA:

                lcd.print("** ALERTA **        ");

                break;

            case ESTADO_CRITICO:

                lcd.print("!!! CRITICO !!!     ");

                break;

            case ESTADO_EMERGENCIA:

                lcd.print("### EMERGENCIA ###  ");

                break;

        }

    }

    

    void enviarDadosSerial() {

        // Formato JSON para integração com sistemas SCADA/supervisório

        Serial.print("{");

        Serial.print("\"timestamp\":");

        Serial.print(millis());

        Serial.print(",\"pressao1\":");

        Serial.print(dados.pressao1, 2);

        Serial.print(",\"pressao2\":");

        Serial.print(dados.pressao2, 2);

        Serial.print(",\"temp1\":");

        Serial.print(dados.temperatura1, 1);

        Serial.print(",\"temp2\":");

        Serial.print(dados.temperatura2, 1);

        Serial.print(",\"vazao\":");

        Serial.print(dados.vazao, 1);

        Serial.print(",\"fotocelulas\":[");

        for (int i = 0; i < 4; i++) {

            Serial.print(dados.fotocelula[i] ? "true" : "false");

            if (i < 3) Serial.print(",");

        }

        Serial.print("],\"estado\":");

        Serial.print(estadoAtual);

        Serial.print(",\"alarme\":");

        Serial.print(alarmeAtivo);

        Serial.print(",\"bomba\":");

        Serial.print(config.bombaAtiva ? "true" : "false");

        Serial.print(",\"valvula\":");

        Serial.print(config.valvulaAberta ? "true" : "false");

        Serial.println("}");

    }

    

    void carregarConfiguracao() {

        // Valores padrão

        config.limitesPressao[0] = PRESSAO_MIN;

        config.limitesPressao[1] = PRESSAO_MAX;

        config.limitesTemp[0] = TEMP_MIN;

        config.limitesTemp[1] = TEMP_MAX;

        config.limitesVazao[0] = VAZAO_MIN;

        config.limitesVazao[1] = VAZAO_MAX;

        config.alarmeAtivo = true;

        config.bombaAtiva = false;

        config.valvulaAberta = true;

    }

    

    void processarComandoSerial() {

        if (Serial.available()) {

            String comando = Serial.readStringUntil('\n');

            comando.trim();

            

            if (comando == "STATUS") {

                enviarDadosSerial();

            } else if (comando == "BOMBA_ON") {

                config.bombaAtiva = true;

                Serial.println("{\"ack\":\"BOMBA_ON\"}");

            } else if (comando == "BOMBA_OFF") {

                config.bombaAtiva = false;

                Serial.println("{\"ack\":\"BOMBA_OFF\"}");

            } else if (comando == "VALVULA_ON") {

                config.valvulaAberta = true;

                Serial.println("{\"ack\":\"VALVULA_ON\"}");

            } else if (comando == "VALVULA_OFF") {

                config.valvulaAberta = false;

                Serial.println("{\"ack\":\"VALVULA_OFF\"}");

            } else if (comando == "RESET_ALARME") {

                alarmeAtivo = ALARME_NENHUM;

                estadoAtual = ESTADO_OK;

                noTone(PIN_BUZZER);

                Serial.println("{\"ack\":\"RESET_ALARME\"}");

            }

        }

    }

};



// ============== INSTÂNCIA E LOOP PRINCIPAL ==============

MonitorTubulacao monitor;



void setup() {

    Serial.begin(115200);

    monitor.inicializar();

    Serial.println("{\"status\":\"Sistema iniciado\"}");

}



void loop() {

    unsigned long agora = millis();

    

    // Leitura de sensores em alta frequência

    if (agora - ultimaLeitura >= INTERVALO_LEITURA) {

        ultimaLeitura = agora;

        monitor.lerSensores();

        estadoAtual = monitor.analisarDados();

        monitor.executarAcoes();

    }

    

    // Atualização do display em frequência menor

    if (agora - ultimoDisplay >= INTERVALO_DISPLAY) {

        ultimoDisplay = agora;

        monitor.atualizarDisplay();

    }

    

    // Log periódico

    if (agora - ultimoLog >= INTERVALO_LOG) {

        ultimoLog = agora;

        monitor.enviarDadosSerial();

    }

    

    // Processar comandos

    monitor.processarComandoSerial();

}                                                                        <!DOCTYPE html>

<html lang="pt-BR">

<head>

    <meta charset="UTF-8">

    <meta name="viewport" content="width=device-width, initial-scale=1.0">

    <title>Monitor de Tubulação Industrial</title>

    <style>

        :root {

            --cor-ok: #2ecc71;

            --cor-alerta: #f39c12;

            --cor-critico: #e74c3c;

            --cor-fundo: #1a1a2e;

            --cor-painel: #16213e;

            --cor-texto: #eee;

        }

        

        * {

            margin: 0;

            padding: 0;

            box-sizing: border-box;

        }

        

        body {

            font-family: 'Segoe UI', system-ui, sans-serif;

            background: var(--cor-fundo);

            color: var(--cor-texto);

            min-height: 100vh;

        }

        

        header {

            background: var(--cor-painel);

            padding: 1rem 2rem;

            display: flex;

            justify-content: space-between;

            align-items: center;

            border-bottom: 2px solid #0f3460;

        }

        

        header h1 {

            font-size: 1.5rem;

            display: flex;

            align-items: center;

            gap: 0.5rem;

        }

        

        .status-conexao {

            display: flex;

            align-items: center;

            gap: 0.5rem;

        }

        

        .led {

            width: 12px;

            height: 12px;

            border-radius: 50%;

            background: #666;

        }

        

        .led.conectado { background: var(--cor-ok); box-shadow: 0 0 10px var(--cor-ok); }

        .led.desconectado { background: var(--cor-critico); }

        

        .container {

            display: grid;

            grid-template-columns: repeat(auto-fit, minmax(300px, 1fr));

            gap: 1.5rem;

            padding: 1.5rem;

            max-width: 1600px;

            margin: 0 auto;

        }

        

        .painel {

            background: var(--cor-painel);

            border-radius: 12px;

            padding: 1.5rem;

            box-shadow: 0 4px 15px rgba(0,0,0,0.3);

        }

        

        .painel h2 {

            font-size: 1rem;

            color: #888;

            margin-bottom: 1rem;

            text-transform: uppercase;

            letter-spacing: 1px;

        }

        

        .gauge-container {

            display: flex;

            justify-content: center;

            margin: 1rem 0;

        }

        

        .gauge {

            position: relative;

            width: 150px;

            height: 150px;

        }

        

        .gauge svg {

            transform: rotate(-90deg);

        }

        

        .gauge-bg {

            fill: none;

            stroke: #333;

            stroke-width: 15;

        }

        

        .gauge-fill {

            fill: none;

            stroke-width: 15;

            stroke-linecap: round;

            transition: stroke-dashoffset 0.5s ease, stroke 0.3s;

        }

        

        .gauge-value {

            position: absolute;

            top: 50%;

            left: 50%;

            transform: translate(-50%, -50%);

            text-align: center;

        }

        

        .gauge-value .numero {

            font-size: 2rem;

            font-weight: bold;

        }

        

        .gauge-value .unidade {

            font-size: 0.8rem;

            color: #888;

        }

        

        .indicador-linear {

            background: #333;

            height: 20px;

            border-radius: 10px;

            overflow: hidden;

            margin: 1rem 0;

        }

        

        .indicador-linear .barra {

            height: 100%;

            border-radius: 10px;

            transition: width 0.3s ease, background 0.3s;

        }

        

        .indicador-info {

            display: flex;

            justify-content: space-between;

            font-size: 0.9rem;

            color: #888;

        }

        

        .fotocelulas-grid {

            display: grid;

            grid-template-columns: repeat(2, 1fr);

            gap: 1rem;

        }

        

        .fotocelula {

            background: #222;

            padding: 1rem;

            border-radius: 8px;

            text-align: center;

        }

        

        .fotocelula .icone {

            font-size: 2rem;

            margin-bottom: 0.5rem;

        }

        

        .fotocelula.ativo .icone {

            color: var(--cor-ok);

            animation: pulse 1s infinite;

        }

        

        .fotocelula.inativo .icone {

            color: #666;

        }

        

        @keyframes pulse {

            0%, 100% { opacity: 1; }

            50% { opacity: 0.5; }

        }

        

        .controles {

            display: grid;

            gap: 1rem;

        }

        

        .controle-item {

            display: flex;

            justify-content: space-between;

            align-items: center;

            padding: 1rem;

            background: #222;

            border-radius: 8px;

        }

        

        .switch {

            position: relative;

            width: 60px;

            height: 30px;

        }

        

        .switch input {

            opacity: 0;

            width: 0;

            height: 0;

        }

        

        .slider {

            position: absolute;

            cursor: pointer;

            top: 0;

            left: 0;

            right: 0;

            bottom: 0;

            background: #444;

            border-radius: 30px;

            transition: 0.3s;

        }

        

        .slider:before {

            position: absolute;

            content: "";

            height: 22px;

            width: 22px;

            left: 4px;

            bottom: 4px;

            background: white;

            border-radius: 50%;

            transition: 0.3s;

        }

        

        input:checked + .slider {

            background: var(--cor-ok);

        }

        

        input:checked + .slider:before {

            transform: translateX(30px);

        }

        

        .alarmes-lista {

            max-height: 200px;

            overflow-y: auto;

        }

        

        .alarme-item {

            padding: 0.75rem;

            border-left: 3px solid;

            margin-bottom: 0.5rem;

            background: #222;

            border-radius: 0 8px 8px 0;

        }

        

        .alarme-item.alerta { border-color: var(--cor-alerta); }

        .alarme-item.critico { border-color: var(--cor-critico); }

        

        .alarme-item .hora {

            font-size: 0.75rem;

            color: #666;

        }

        

        .status-geral {

            grid-column: 1 / -1;

            text-align: center;

            padding: 2rem;

        }

        

        .status-geral.ok { background: linear-gradient(135deg, #1a472a, #2ecc71); }

        .status-geral.alerta { background: linear-gradient(135deg, #4a3500, #f39c12); }

        .status-geral.critico { background: linear-gradient(135deg, #4a0e0e, #e74c3c); }

        

        .status-geral h2 {

            color: white;

            font-size: 2rem;

            margin-bottom: 0.5rem;

        }

        

        .grafico-container {

            height: 200px;

            position: relative;

        }

        

        canvas {

            width: 100% !important;

            height: 100% !important;

        }

    </style>

</head>

<body>

    <header>

        <h1>🏭 Monitor de Tubulação Industrial</h1>

        <div class="status-conexao">

            <div class="led" id="ledConexao"></div>

            <span id="statusTexto">Conectando...</span>

        </div>

    </header>

    

    <div class="container">

        <!-- Status Geral -->

        <div class="painel status-geral ok" id="statusGeral">

            <h2>SISTEMA NORMAL</h2>

            <p>Todos os parâmetros dentro dos limites</p>

        </div>

        

        <!-- Pressão -->

        <div class="painel">

            <h2>📊 Pressão</h2>

            <div style="display: flex; justify-content: space-around;">

                <div class="gauge-container">

                    <div class="gauge">

                        <svg viewBox="0 0 100 100">

                            <circle class="gauge-bg" cx="50" cy="50" r="40"/>

                            <circle class="gauge-fill" id="gaugePressao1" cx="50" cy="50" r="40" 

                                    stroke-dasharray="251.2" stroke-dashoffset="251.2"/>

                        </svg>

                        <div class="gauge-value">

                            <div class="numero" id="valorPressao1">0.0</div>

                            <div class="unidade">bar (S1)</div>

                        </div>

                    </div>

                </div>

                <div class="gauge-container">

                    <div class="gauge">

                        <svg viewBox="0 0 100 100">

                            <circle class="gauge-bg" cx="50" cy="50" r="40"/>

                            <circle class="gauge-fill" id="gaugePressao2" cx="50" cy="50" r="40" 

                                    stroke-dasharray="251.2" stroke-dashoffset="251.2"/>

                        </svg>

                        <div class="gauge-value">

                            <div class="numero" id="valorPressao2">0.0</div>

                            <div class="unidade">bar (S2)</div>

                        </div>

                    </div>

                </div>

            </div>

            <div class="indicador-info">

                <span>Min: 2 bar</span>

                <span>Max: 10 bar</span>

            </div>

        </div>

        

        <!-- Temperatura -->

        <div class="painel">

            <h2>🌡️ Temperatura</h2>

            <div style="display: flex; justify-content: space-around;">

                <div class="gauge-container">

                    <div class="gauge">

                        <svg viewBox="0 0 100 100">

                            <circle class="gauge-bg" cx="50" cy="50" r="40"/>

                            <circle class="gauge-fill" id="gaugeTemp1" cx="50" cy="50" r="40" 

                                    stroke-dasharray="251.2" stroke-dashoffset="251.2"/>

                        </svg>

                        <div class="gauge-value">

                            <div class="numero" id="valorTemp1">0</div>

                            <div class="unidade">°C (S1)</div>

                        </div>

                    </div>

                </div>

                <div class="gauge-container">

                    <div class="gauge">

                        <svg viewBox="0 0 100 100">

                            <circle class="gauge-bg" cx="50" cy="50" r="40"/>

                            <circle class="gauge-fill" id="gaugeTemp2" cx="50" cy="50" r="40" 

                                    stroke-dasharray="251.2" stroke-dashoffset="251.2"/>

                        </svg>

                        <div class="gauge-value">

                            <div class="numero" id="valorTemp2">0</div>

                            <div class="unidade">°C (S2)</div>

                        </div>

                    </div>

                </div>

            </div>

            <div class="indicador-info">

                <span>Min: 5°C</span>

                <span>Max: 80°C</span>

            </div>

        </div>

        

        <!-- Vazão -->

        <div class="painel">

            <h2>💧 Vazão</h2>

            <div class="gauge-container">

                <div class="gauge">

                    <svg viewBox="0 0 100 100">

                        <circle class="gauge-bg" cx="50" cy="50" r="40"/>

                        <circle class="gauge-fill" id="gaugeVazao" cx="50" cy="50" r="40" 

                                stroke-dasharray="251.2" stroke-dashoffset="251.2"/>

                    </svg>

                    <div class="gauge-value">

                        <div class="numero" id="valorVazao">0</div>

                        <div class="unidade">L/min</div>

                    </div>

                </div>

            </div>

            <div class="indicador-linear">

                <div class="barra" id="barraVazao" style="width: 0%"></div>

            </div>

            <div class="indicador-info">

                <span>Min: 10 L/min</span>

                <span>Max: 500 L/min</span>

            </div>

        </div>

        

        <!-- Fotocélulas -->

        <div class="painel">

            <h2>👁️ Fotocélulas</h2>

            <div class="fotocelulas-grid">

                <div class="fotocelula inativo" id="foto1">

                    <div class="icone">◉</div>

                    <div>Fluxo 1</div>

                </div>

                <div class="fotocelula inativo" id="foto2">

                    <div class="icone">◉</div>

                    <div>Fluxo 2</div>

                </div>

                <div class="fotocelula inativo" id="foto3">

                    <div class="icone">◉</div>

                    <div>Vazamento 1</div>

                </div>

                <div class="fotocelula inativo" id="foto4">

                    <div class="icone">◉</div>

                    <div>Vazamento 2</div>

                </div>

            </div>

        </div>

        

        <!-- Controles -->

        <div class="painel">

            <h2>⚙️ Controles</h2>

            <div class="controles">

                <div class="controle-item">

                    <span>💨 Bomba</span>

                    <label class="switch">

                        <input type="checkbox" id="switchBomba" onchange="enviarComando('BOMBA')">

                        <span class="slider"></span>

                    </label>

                </div>

                <div class="controle-item">

                    <span>🔧 Válvula</span>

                    <label class="switch">

                        <input type="checkbox" id="switchValvula" onchange="enviarComando('VALVULA')">

                        <span class="slider"></span>

                    </label>

                </div>

                <div class="controle-item">

                    <span>🔔 Alarme</span>

                    <button onclick="enviarComando('RESET_ALARME')" 

                            style="padding: 0.5rem 1rem; background: #e74c3c; border: none; 

                                   color: white; border-radius: 5px; cursor: pointer;">

                        Reset

                    </button>

                </div>

            </div>

        </div>

        

        <!-- Alarmes -->

        <div class="painel">

            <h2>🚨 Histórico de Alarmes</h2>

            <div class="alarmes-lista" id="listaAlarmes">

                <div class="alarme-item alerta">

                    <strong>Pressão elevada</strong>

                    <div class="hora">Aguardando conexão...</div>

                </div>

            </div>

        </div>

        

        <!-- Gráfico de Tendência -->

        <div class="painel" style="grid-column: span 2;">

            <h2>📈 Tendência (últimos 5 min)</h2>

            <div class="grafico-container">

                <canvas id="graficoTendencia"></canvas>

            </div>

        </div>

    </div>



    <script src="[cdn.jsdelivr.net](https://cdn.jsdelivr.net/npm/chart.js)"></script>

    <script>

        // Configuração

        const CONFIG = {

            wsUrl: 'ws://localhost:8080', // Ajustar para o servidor real

            pressaoMax: 15,

            tempMax: 100,

            vazaoMax: 600,

            historicoMax: 60

        };

        

        // Estado global

        let ws = null;

        let historico = {

            labels: [],

            pressao: [],

            temperatura: [],

            vazao: []

        };

        let chart = null;

        

        // Inicialização do gráfico

        function inicializarGrafico() {

            const ctx = document.getElementById('graficoTendencia').getContext('2d');

            chart = new Chart(ctx, {

                type: 'line',

                data: {

                    labels: historico.labels,

                    datasets: [

                        {

                            label: 'Pressão (bar)',

                            data: historico.pressao,

                            borderColor: '#3498db',

                            backgroundColor: 'rgba(52, 152, 219, 0.1)',

                            tension: 0.3,

                            fill: true

                        },

                        {

                            label: 'Temperatura (°C)',

                            data: historico.temperatura,

                            borderColor: '#e74c3c',

                            backgroundColor: 'rgba(231, 76, 60, 0.1)',

                            tension: 0.3,

                            fill: true

                        },

                        {

                            label: 'Vazão (L/min ÷10)',

                            data: historico.vazao,

                            borderColor: '#2ecc71',

                            backgroundColor: 'rgba(46, 204, 113, 0.1)',

                            tension: 0.3,

                            fill: true

                        }

                    ]

                },

                options: {

                    responsive: true,

                    maintainAspectRatio: false,

                    plugins: {

                        legend: {

                            labels: { color: '#888' }

                        }

                    },

                    scales: {

                        x: {

                            grid: { color: '#333' },

                            ticks: { color: '#888' }

                        },

                        y: {

                            grid: { color: '#333' },

                            ticks: { color: '#888' }

                        }

                    }

                }

            });

        }

        

        // Atualizar gauge circular

        function atualizarGauge(elementoId, valor, maximo, valorElemento) {

            const gauge = document.getElementById(elementoId);

            const valorEl = document.getElementById(valorElemento);

            

            const percentual = Math.min(valor / maximo, 1);

            const circumference = 251.2;

            const offset = circumference * (1 - percentual);

            

            gauge.style.strokeDashoffset = offset;

            

            // Cor baseada no valor

            if (percentual > 0.8) {

                gauge.style.stroke = '#e74c3c';

            } else if (percentual > 0.6) {

                gauge.style.stroke = '#f39c12';

            } else {

                gauge.style.stroke = '#2ecc71';

            }

            

            valorEl.textContent = valor.toFixed(1);

        }

        

        // Processar dados recebidos

        function processarDados(dados) {

            // Atualizar pressão

            atualizarGauge('gaugePressao1', dados.pressao1, CONFIG.pressaoMax, 'valorPressao1');

            atualizarGauge('gaugePressao2', dados.pressao2, CONFIG.pressaoMax, 'valorPressao2');

            

            // Atualizar temperatura

            atualizarGauge('gaugeTemp1', dados.temp1, CONFIG.tempMax, 'valorTemp1');

            atualizarGauge('gaugeTemp2', dados.temp2, CONFIG.tempMax, 'valorTemp2');

            

            // Atualizar vazão

            atualizarGauge('gaugeVazao', dados.vazao, CONFIG.vazaoMax, 'valorVazao');

            const percentualVazao = (dados.vazao / CONFIG.vazaoMax) * 100;

            const barraVazao = document.getElementById('barraVazao');

            barraVazao.style.width = `${percentualVazao}%`;

            barraVazao.style.background = percentualVazao > 80 ? '#e74c3c' : 

                                          percentualVazao > 60 ? '#f39c12' : '#2ecc71';

            

            // Atualizar fotocélulas

            dados.fotocelulas.forEach((ativo, i) => {

                const el = document.getElementById(`foto${i + 1}`);

                el.className = `fotocelula ${ativo ? 'ativo' : 'inativo'}`;

            });

            

            // Atualizar controles

            document.getElementById('switchBomba').checked = dados.bomba;

            document.getElementById('switchValvula').checked = dados.valvula;

            

            // Atualizar status geral

            const statusEl = document.getElementById('statusGeral');

            statusEl.className = 'painel status-geral';

            

            switch(dados.estado) {

                case 0:

                    statusEl.classList.add('ok');

                    statusEl.innerHTML = '<h2>SISTEMA NORMAL</h2><p>Todos os parâmetros dentro dos limites</p>';

                    break;

                case 1:

                    statusEl.classList.add('alerta');

                    statusEl.innerHTML = '<h2>⚠️ ALERTA</h2><p>Parâmetros fora do normal</p>';

                    break;

                case 2:

                case 3:

                    statusEl.classList.add('critico');

                    statusEl.innerHTML = '<h2>🚨 CRÍTICO</h2><p>Ação imediata necessária!</p>';

                    break;

            }

            

            // Adicionar ao histórico do gráfico

            const agora = new Date().toLocaleTimeString('pt-BR', {hour: '2-digit', minute: '2-digit', second: '2-digit'});

            historico.labels.push(agora);

            historico.pressao.push((dados.pressao1 + dados.pressao2) / 2);

            historico.temperatura.push((dados.temp1 + dados.temp2) / 2);

            historico.vazao.push(dados.vazao / 10); // Dividir por 10 para escala

            

            // Limitar tamanho do histórico

            if (historico.labels.length > CONFIG.historicoMax) {

                historico.labels.shift();

                historico.pressao.shift();

                historico.temperatura.shift();

                historico.vazao.shift();

            }

            

            // Atualizar gráfico

            if (chart) {

                chart.update('none');

            }

            

            // Adicionar alarme se necessário

            if (dados.alarme > 0) {

                adicionarAlarme(dados.alarme);

            }

        }

        

        // Adicionar alarme à lista

        function adicionarAlarme(tipo) {

            const tipos = {

                1: 'Pressão alta',

                2: 'Pressão baixa',

                3: 'Temperatura alta',

                4: 'Vazão baixa',

                5: 'Vazão alta',

                6: 'Obstrução detectada',

                7: 'Vazamento detectado'

            };

            

            const lista = document.getElementById('listaAlarmes');

            const classe = tipo >= 6 ? 'critico' : 'alerta';

            const hora = new Date().toLocaleTimeString('pt-BR');

            

            const alarmeHtml = `

                <div class="alarme-item ${classe}">

                    <strong>${tipos[tipo] || 'Alarme desconhecido'}</strong>

                    <div class="hora">${hora}</div>

                </div>

            `;

            

            lista.insertAdjacentHTML('afterbegin', alarmeHtml);

            

            // Limitar quantidade de alarmes exibidos

            while (lista.children.length > 10) {

                lista.lastChild.remove();

            }

        }

        

        // Enviar comando

        function enviarComando(tipo) {

            if (!ws || ws.readyState !== WebSocket.OPEN) {

                console.error('WebSocket não conectado');

                return;

            }

            

            let comando;

            switch(tipo) {

                case 'BOMBA':

                    comando = document.getElementById('switchBomba').checked ? 'BOMBA_ON' : 'BOMBA_OFF';

                    break;

                case 'VALVULA':

                    comando = document.getElementById('switchValvula').checked ? 'VALVULA_ON' : 'VALVULA_OFF';

                    break;

                default:

                    comando = tipo;

            }

            

            ws.send(comando);

        }

        

        // Conectar WebSocket

        function conectar() {

            ws = new WebSocket(CONFIG.wsUrl);

            

            ws.onopen = () => {

                document.getElementById('ledConexao').className = 'led conectado';

                document.getElementById('statusTexto').textContent = 'Conectado';

            };

            

            ws.onmessage = (evento) => {

                try {

                    const dados = JSON.parse(evento.data);

                    processarDados(dados);

                } catch (e) {

                    console.error('Erro ao processar dados:', e);

                }

            };

            

            ws.onclose = () => {

                document.getElementById('ledConexao').className = 'led desconectado';

                document.getElementById('statusTexto').textContent = 'Desconectado';

                

                // Reconectar após 3 segundos

                setTimeout(conectar, 3000);

            };

            

            ws.onerror = (erro) => {

                console.error('Erro WebSocket:', erro);

            };

        }

        

        // Simulação de dados (remover em produção)

        function simularDados() {

            const dadosSimulados = {

                timestamp: Date.now(),

                pressao1: 5 + Math.random() * 3,

                pressao2: 5 + Math.random() * 3,

                temp1: 40 + Math.random() * 20,

                temp2: 40 + Math.random() * 20,

                vazao: 100 + Math.random() * 200,

                fotocelulas: [

                    Math.random() > 0.5,

                    Math.random() > 0.5,

                    Math.random() > 0.9,

                    Math.random() > 0.9

                ],

                estado: Math.random() > 0.9 ? 1 : 0,

                alarme: Math.random() > 0.95 ? Math.floor(Math.random() * 7) + 1 : 0,

                bomba: true,

                valvula: true

            };

            

            processarDados(dadosSimulados);

        }

        

        // Inicialização

        document.addEventListener('DOMContentLoaded', () => {

            inicializarGrafico();

            

            // Para produção, descomentar a linha abaixo e remover a simulação

            // conectar();

            

            // Simulação (remover em produção)

            document.getElementById('ledConexao').className = 'led conectado';

            document.getElementById('statusTexto').textContent = 'Simulação';

            setInterval(simularDados, 1000);

        });

    </script>

</body>

</html>#!/usr/bin/env python3

"""

Servidor Bridge - Comunicação Serial <-> WebSocket

Para sistema de monitoramento de tubulação industrial

"""



import asyncio

import json

import logging

from datetime import datetime

from typing import Set



import serial

import serial.tools.list_ports

import websockets



# Configuração de logging

logging.basicConfig(

    level=logging.INFO,

    format='%(asctime)s - %(levelname)s - %(message)s'

)

logger = logging.getLogger(__name__)





class SerialBridge:

    """Gerencia comunicação serial com o microcontrolador."""

    

    def __init__(self, port: str = None, baudrate: int = 115200):

        self.port = port

        self.baudrate = baudrate

        self.serial_conn = None

        self.connected = False

    

    def auto_detect_port(self) -> str | None:

        """Detecta automaticamente a porta do Arduino/ESP32."""

        ports = serial.tools.list_ports.comports()

        for port in ports:

            # Procura por identificadores comuns de Arduino/ESP32

            if any(id in port.description.lower() for id in ['arduino', 'esp32', 'ch340', 'cp210']):

                logger.info(f"Dispositivo encontrado: {port.device} - {port.description}")

                return port.device

        return None

    

    def connect(self) -> bool:

        """Estabelece conexão serial."""

        try:

            if not self.port:

                self.port = self.auto_detect_port()

                if not self.port:

                    logger.error("Nenhum dispositivo encontrado")

                    return False

            

            self.serial_conn = serial.Serial(

                port=self.port,

                baudrate=self.baudrate,

                timeout=1

            )

            self.connected = True

            logger.info(f"Conectado a {self.port}")

            return True

            

        except serial.SerialException as e:

            logger.error(f"Erro ao conectar: {e}")

            return False

    

    def disconnect(self):

        """Encerra conexão serial."""

        if self.serial_conn and self.serial_conn.is_open:

            self.serial_conn.close()

            self.connected = False

            logger.info("Conexão serial encerrada")

    

    def read_data(self) -> dict | None:

        """Lê dados do microcontrolador."""

        if not self.connected or not self.serial_conn:

            return None

        

        try:

            if self.serial_conn.in_waiting > 0:

                line = self.serial_conn.readline().decode('utf-8').strip()

                if line.startswith('{') and line.endswith('}'):

                    return json.loads(line)

        except (json.JSONDecodeError, UnicodeDecodeError) as e:

            logger.warning(f"Erro ao decodificar dados: {e}")

        except serial.SerialException as e:

            logger.error(f"Erro de comunicação serial: {e}")

            self.connected = False

        

        return None

    

    def send_command(self, command: str) -> bool:

        """Envia comando para o microcontrolador."""

        if not self.connected or not self.serial_conn:

            return False

        

        try:

            self.serial_conn.write(f"{command}\n".encode('utf-8'))

            logger.info(f"Comando enviado: {command}")

            return True

        except serial.SerialException as e:

            logger.error(f"Erro ao enviar comando: {e}")

            return False





class DataLogger:

    """Registra dados para análise histórica."""

    

    def __init__(self, filename: str = "dados_tubulacao.json"):

        self.filename = filename

        self.buffer: list[dict] = []

        self.buffer_max = 100

    

    def log(self, data: dict):

        """Adiciona dados ao buffer e persiste periodicamente."""

        data['logged_at'] = datetime.now().isoformat()

        self.buffer.append(data)

        

        if len(self.buffer) >= self.buffer_max:

            self.flush()

    

    def flush(self):

        """Persiste dados em disco."""

        if not self.buffer:

            return

        

        try:

            # Append ao arquivo existente

            with open(self.filename, 'a') as f:

                for entry in self.buffer:

                    f.write(json.dumps(entry) + '\n')

            

            logger.info(f"{len(self.buffer)} registros salvos")

            self.buffer.clear()

            

        except IOError as e:

            logger.error(f"Erro ao salvar dados: {e}")





class WebSocketServer:

    """Servidor WebSocket para interface web."""

    

    def __init__(self, host: str = "0.0.0.0", port: int = 8080):

        self.host = host

        self.port = port

        self.clients: Set[websockets.WebSocketServerProtocol] = set()

        self.serial_bridge = SerialBridge()

        self.data_logger = DataLogger()

        self.running = False

    

    async def register_client(self, websocket):

        """Registra novo cliente WebSocket."""

        self.clients.add(websocket)

        logger.info(f"Cliente conectado. Total: {len(self.clients)}")

    

    async def unregister_client(self, websocket):

        """Remove cliente WebSocket."""

        self.clients.discard(websocket)

        logger.info(f"Cliente desconectado. Total: {len(self.clients)}")

    

    async def broadcast(self, message: str):

        """Envia mensagem para todos os clientes."""

        if self.clients:

            await asyncio.gather(

                *[client.send(message) for client in self.clients],

                return_exceptions=True

            )

    

    async def handle_client(self, websocket, path):

        """Gerencia conexão de um cliente."""

        await self.register_client(websocket)

        

        try:

            async for message in websocket:

                # Processa comandos do cliente

                message = message.strip()

                logger.info(f"Comando recebido: {message}")

                

                if self.serial_bridge.send_command(message):

                    await websocket.send(json.dumps({

                        "ack": message,

                        "status": "ok"

                    }))

                else:

                    await websocket.send(json.dumps({

                        "ack": message,

                        "status": "error",

                        "message": "Falha ao enviar comando"

                    }))

                    

        except websockets.ConnectionClosed:

            pass

        finally:

            await self.unregister_client(websocket)

    

    async def serial_reader(self):

        """Loop de leitura serial assíncrono."""

        while self.running:

            if not self.serial_bridge.connected:

                if not self.serial_bridge.connect():

                    await asyncio.sleep(5)

                    continue

            

            data = self.serial_bridge.read_data()

            if data:

                # Log dos dados

                self.data_logger.log(data)

                

                # Broadcast para clientes WebSocket

                await self.broadcast(json.dumps(data))

            

            await asyncio.sleep(0.1)

    

    async def start(self):

        """Inicia o servidor."""

        self.running = True

        

        # Conectar serial

        self.serial_bridge.connect()

        

        # Iniciar servidor WebSocket

        server = await websockets.serve(

            self.handle_client,

            self.host,

            self.port

        )

        

        logger.info(f"Servidor WebSocket iniciado em ws://{self.host}:{self.port}")

        

        # Iniciar leitor serial

        reader_task = asyncio.create_task(self.serial_reader())

        

        try:

            await asyncio.gather(

                server.wait_closed(),

                reader_task

            )

        except asyncio.CancelledError:

            pass

        finally:

            self.running = False

            self.serial_bridge.disconnect()

            self.data_logger.flush()





async def main():

    """Função principal."""

    server = WebSocketServer()

    

    try:

        await server.start()

    except KeyboardInterrupt:

        logger.info("Servidor encerrado pelo usuário")





if __name__ == "__main__":

    asyncio.run(main())Sistema de Monitoramento de Tubulação Industrial



Vou criar um sistema funcional completo com sensores de pressão, temperatura, vazão e fotocélulas para detecção de objetos/vazamentos.



Arquitetura do Sistema



``mermaid

graph TB

    subgraph Sensores

        S1[Sensor Pressão]

        S2[Sensor Temperatura]

        S3[Sensor Vazão]

        S4[Fotocélula 1]

        S5[Fotocélula 2]

    end

    

    subgraph Controlador

        UC[Microcontrolador]

        ADC[Conversor A/D]

        RTC[Relógio Tempo Real]

    end

    

    subgraph Interface

        LCD[Display LCD]

        LED[LEDs Status]

        BUZ[Buzzer Alarme]

        COM[Comunicação Serial/WiFi]

    end

    

    S1 --> ADC

    S2 --> ADC

    S3 --> ADC

    S4 --> UC

    S5 --> UC

    ADC --> UC

    RTC --> UC

    UC --> LCD

    UC --> LED

    UC --> BUZ

    UC --> COM

`



Código do Microcontrolador (Arduino/ESP32)



`cpp

// Sistema de Monitoramento de Tubulação Industrial

// Compatível com Arduino Mega ou ESP32



#include <Wire.h>

#include <LiquidCrystalI2C.h>

#include <EEPROM.h>



// ============== CONFIGURAÇÃO DE PINOS ==============

// Sensores Analógicos

#define PINPRESSAO1     A0

#define PINPRESSAO2     A1

#define PINTEMPERATURA1 A2

#define PINTEMPERATURA2 A3

#define PINVAZAO         A4



// Fotocélulas (Digitais)

#define PINFOTOCELULA1  2   // Interrupção externa

#define PINFOTOCELULA2  3   // Interrupção externa

#define PINFOTOCELULA3  4

#define PINFOTOCELULA4  5



// Saídas

#define PINRELEBOMBA    6

#define PINRELEVALVULA  7

#define PINBUZZER        8

#define PINLEDOK        9

#define PINLEDALERTA    10

#define PINLEDCRITICO   11



// ============== CONSTANTES DO SISTEMA ==============

// Limites de operação

const float PRESSAOMIN = 2.0;      // bar

const float PRESSAOMAX = 10.0;     // bar

const float PRESSAOCRITICA = 12.0; // bar



const float TEMPMIN = 5.0;         // °C

const float TEMPMAX = 80.0;        // °C

const float TEMPCRITICA = 95.0;    // °C



const float VAZAOMIN = 10.0;       // L/min

const float VAZAOMAX = 500.0;      // L/min



// Calibração dos sensores (ajustar conforme hardware)

const float PRESSAOESCALA = 15.0 / 1023.0;    // 0-15 bar para 0-5V

const float TEMPESCALA = 150.0 / 1023.0;      // 0-150°C para 0-5V

const float VAZAOESCALA = 600.0 / 1023.0;     // 0-600 L/min



// Temporização

const unsigned long INTERVALOLEITURA = 100;    // ms

const unsigned long INTERVALODISPLAY = 500;    // ms

const unsigned long INTERVALOLOG = 5000;       // ms

const unsigned long TIMEOUTFOTOCELULA = 30000; // ms



// ============== ESTRUTURAS DE DADOS ==============

enum EstadoSistema {

    ESTADOOK,

    ESTADOALERTA,

    ESTADOCRITICO,

    ESTADOEMERGENCIA

};



enum TipoAlarme {

    ALARMENENHUM,

    ALARMEPRESSAOALTA,

    ALARMEPRESSAOBAIXA,

    ALARMETEMPERATURAALTA,

    ALARMEVAZAOBAIXA,

    ALARMEVAZAOALTA,

    ALARMEOBSTRUCAO,

    ALARMEVAZAMENTO

};



struct DadosSensor {

    float pressao1;

    float pressao2;

    float temperatura1;

    float temperatura2;

    float vazao;

    bool fotocelula[4];

    unsigned long ultimaDeteccao[4];

};



struct ConfiguracaoSistema {

    float limitesPressao[2];    // [min, max]

    float limitesTemp[2];       // [min, max]

    float limitesVazao[2];      // [min, max]

    bool alarmeAtivo;

    bool bombaAtiva;

    bool valvulaAberta;

};



// ============== VARIÁVEIS GLOBAIS ==============

LiquidCrystalI2C lcd(0x27, 20, 4);



DadosSensor dados;

ConfiguracaoSistema config;

EstadoSistema estadoAtual = ESTADOOK;

TipoAlarme alarmeAtivo = ALARMENENHUM;



volatile unsigned long pulsosFotocelula1 = 0;

volatile unsigned long pulsosFotocelula2 = 0;



unsigned long ultimaLeitura = 0;

unsigned long ultimoDisplay = 0;

unsigned long ultimoLog = 0;



// Buffer circular para histórico

#define TAMANHOHISTORICO 60

float historicoPressao[TAMANHOHISTORICO];

float historicoTemp[TAMANHOHISTORICO];

int indiceHistorico = 0;



// ============== FUNÇÕES DE INTERRUPÇÃO ==============

void IRAMATTR isrFotocelula1() {

    pulsosFotocelula1++;

    dados.ultimaDeteccao[0] = millis();

}



void IRAMATTR isrFotocelula2() {

    pulsosFotocelula2++;

    dados.ultimaDeteccao[1] = millis();

}



// ============== CLASSE PRINCIPAL DO SISTEMA ==============

class MonitorTubulacao {

private:

    // Filtro média móvel para suavizar leituras

    float filtroMediaMovel(float novoValor, float buffer, int tamanho, int indice) {

        buffer[indice] = novoValor;

        indice = (indice + 1) % tamanho;

        

        float soma = 0;

        for (int i = 0; i < tamanho; i++) {

            soma += buffer[i];

        }

        return soma / tamanho;

    }

    

    // Detecção de tendência (derivada)

    float calcularTendencia(float historico, int tamanho) {

        if (tamanho < 2) return 0;

        

        float somaX = 0, somaY = 0, somaXY = 0, somaX2 = 0;

        for (int i = 0; i < tamanho; i++) {

            somaX += i;

            somaY += historico[i];

            somaXY += i  historico[i];

            somaX2 += i  i;

        }

        

        float n = tamanho;

        return (n  somaXY - somaX  somaY) / (n  somaX2 - somaX  somaX);

    }



public:

    void inicializar() {

        // Configurar pinos

        pinMode(PINPRESSAO1, INPUT);

        pinMode(PINPRESSAO2, INPUT);

        pinMode(PINTEMPERATURA1, INPUT);

        pinMode(PINTEMPERATURA2, INPUT);

        pinMode(PINVAZAO, INPUT);

        

        pinMode(PINFOTOCELULA1, INPUTPULLUP);

        pinMode(PINFOTOCELULA2, INPUTPULLUP);

        pinMode(PINFOTOCELULA3, INPUTPULLUP);

        pinMode(PINFOTOCELULA4, INPUTPULLUP);

        

        pinMode(PINRELEBOMBA, OUTPUT);

        pinMode(PINRELEVALVULA, OUTPUT);

        pinMode(PINBUZZER, OUTPUT);

        pinMode(PINLEDOK, OUTPUT);

        pinMode(PINLEDALERTA, OUTPUT);

        pinMode(PINLEDCRITICO, OUTPUT);

        

        // Configurar interrupções para fotocélulas

        attachInterrupt(digitalPinToInterrupt(PINFOTOCELULA1), isrFotocelula1, FALLING);

        attachInterrupt(digitalPinToInterrupt(PINFOTOCELULA2), isrFotocelula2, FALLING);

        

        // Inicializar LCD

        lcd.init();

        lcd.backlight();

        lcd.clear();

        lcd.setCursor(0, 0);

        lcd.print("Sistema Monitor");

        lcd.setCursor(0, 1);

        lcd.print("Tubulacao v2.0");

        

        // Carregar configuração da EEPROM

        carregarConfiguracao();

        

        // Estados iniciais

        digitalWrite(PINLEDOK, HIGH);

        digitalWrite(PINRELEVALVULA, HIGH);  // Válvula aberta

        

        delay(2000);

        lcd.clear();

    }

    

    void lerSensores() {

        // Leitura analógica com conversão

        int rawPressao1 = analogRead(PINPRESSAO1);

        int rawPressao2 = analogRead(PINPRESSAO2);

        int rawTemp1 = analogRead(PINTEMPERATURA1);

        int rawTemp2 = analogRead(PINTEMPERATURA2);

        int rawVazao = analogRead(PINVAZAO);

        

        // Conversão para unidades reais

        dados.pressao1 = rawPressao1  PRESSAOESCALA;

        dados.pressao2 = rawPressao2  PRESSAOESCALA;

        dados.temperatura1 = rawTemp1  TEMPESCALA - 40; // Offset para sensor

        dados.temperatura2 = rawTemp2  TEMPESCALA - 40;

        dados.vazao = rawVazao  VAZAOESCALA;

        

        // Leitura fotocélulas

        dados.fotocelula[0] = !digitalRead(PINFOTOCELULA1); // Ativo baixo

        dados.fotocelula[1] = !digitalRead(PINFOTOCELULA2);

        dados.fotocelula[2] = !digitalRead(PINFOTOCELULA3);

        dados.fotocelula[3] = !digitalRead(PINFOTOCELULA4);

        

        // Atualizar timestamp das fotocélulas

        unsigned long agora = millis();

        for (int i = 2; i < 4; i++) {

            if (dados.fotocelula[i]) {

                dados.ultimaDeteccao[i] = agora;

            }

        }

        

        // Armazenar no histórico

        historicoPressao[indiceHistorico] = (dados.pressao1 + dados.pressao2) / 2;

        historicoTemp[indiceHistorico] = (dados.temperatura1 + dados.temperatura2) / 2;

        indiceHistorico = (indiceHistorico + 1) % TAMANHOHISTORICO;

    }

    

    EstadoSistema analisarDados() {

        alarmeAtivo = ALARMENENHUM;

        EstadoSistema novoEstado = ESTADOOK;

        

        float pressaoMedia = (dados.pressao1 + dados.pressao2) / 2;

        float tempMedia = (dados.temperatura1 + dados.temperatura2) / 2;

        float diffPressao = abs(dados.pressao1 - dados.pressao2);

        

        // Verificar pressão

        if (pressaoMedia >= PRESSAOCRITICA || pressaoMedia < PRESSAOMIN  0.5) {

            alarmeAtivo = pressaoMedia >= PRESSAOCRITICA ? ALARMEPRESSAOALTA : ALARMEPRESSAOBAIXA;

            novoEstado = ESTADOCRITICO;

        } else if (pressaoMedia > PRESSAOMAX || pressaoMedia < PRESSAOMIN) {

            alarmeAtivo = pressaoMedia > PRESSAOMAX ? ALARMEPRESSAOALTA : ALARMEPRESSAOBAIXA;

            novoEstado = max(novoEstado, ESTADOALERTA);

        }

        

        // Verificar temperatura

        if (tempMedia >= TEMPCRITICA) {

            alarmeAtivo = ALARMETEMPERATURAALTA;

            novoEstado = ESTADOCRITICO;

        } else if (tempMedia > TEMPMAX) {

            alarmeAtivo = ALARMETEMPERATURAALTA;

            novoEstado = max(novoEstado, ESTADOALERTA);

        }

        

        // Verificar vazão

        if (dados.vazao < VAZAOMIN && config.bombaAtiva) {

            alarmeAtivo = ALARMEVAZAOBAIXA;

            novoEstado = max(novoEstado, ESTADOALERTA);

        } else if (dados.vazao > VAZAOMAX) {

            alarmeAtivo = ALARMEVAZAOALTA;

            novoEstado = max(novoEstado, ESTADOALERTA);

        }

        

        // Verificar diferença de pressão (possível obstrução)

        if (diffPressao > 2.0 && config.bombaAtiva) {

            alarmeAtivo = ALARMEOBSTRUCAO;

            novoEstado = max(novoEstado, ESTADOALERTA);

        }

        

        // Verificar fotocélulas (detecção de vazamento/obstrução)

        if (verificarVazamento()) {

            alarmeAtivo = ALARMEVAZAMENTO;

            novoEstado = ESTADOCRITICO;

        }

        

        // Análise preditiva - tendência de aumento

        float tendenciaPressao = calcularTendencia(historicoPressao, TAMANHOHISTORICO);

        float tendenciaTemp = calcularTendencia(historicoTemp, TAMANHOHISTORICO);

        

        if (tendenciaPressao > 0.1 && pressaoMedia > PRESSAOMAX  0.8) {

            novoEstado = max(novoEstado, ESTADOALERTA);

        }

        if (tendenciaTemp > 0.2 && tempMedia > TEMPMAX  0.8) {

            novoEstado = max(novoEstado, ESTADOALERTA);

        }

        

        return novoEstado;

    }

    

    bool verificarVazamento() {

        // Lógica: se fotocélulas de passagem detectam mas vazão é baixa,

        // ou se fotocélulas de nível detectam acúmulo inesperado

        

        unsigned long agora = millis();

        

        // Verifica se há detecção nas fotocélulas de monitoramento externo

        // (posicionadas para detectar gotejamento/acúmulo)

        if (dados.fotocelula[2] || dados.fotocelula[3]) {

            // Detecção de líquido onde não deveria haver

            return true;

        }

        

        // Verifica inconsistência entre vazão e detecção de passagem

        if (config.bombaAtiva && dados.vazao > VAZAOMIN) {

            // Se há vazão mas fotocélulas de fluxo não detectam passagem

            unsigned long tempoSemDeteccao1 = agora - dados.ultimaDeteccao[0];

            unsigned long tempoSemDeteccao2 = agora - dados.ultimaDeteccao[1];

            

            if (tempoSemDeteccao1 > TIMEOUTFOTOCELULA && 

                tempoSemDeteccao2 > TIMEOUTFOTOCELULA) {

                // Possível vazamento antes dos sensores de fluxo

                return true;

            }

        }

        

        return false;

    }

    

    void executarAcoes() {

        // Atualizar LEDs

        digitalWrite(PINLEDOK, estadoAtual == ESTADOOK);

        digitalWrite(PINLEDALERTA, estadoAtual == ESTADOALERTA);

        digitalWrite(PINLEDCRITICO, estadoAtual >= ESTADOCRITICO);

        

        // Ações baseadas no estado

        switch (estadoAtual) {

            case ESTADOOK:

                config.bombaAtiva = true;

                config.valvulaAberta = true;

                noTone(PINBUZZER);

                break;

                

            case ESTADOALERTA:

                // Alerta sonoro intermitente

                if ((millis() / 500) % 2) {

                    tone(PINBUZZER, 2000);

                } else {

                    noTone(PINBUZZER);

                }

                break;

                

            case ESTADOCRITICO:

            case ESTADOEMERGENCIA:

                // Ações de emergência

                if (alarmeAtivo == ALARMEPRESSAOALTA || 

                    alarmeAtivo == ALARMEVAZAMENTO) {

                    // Desligar bomba e abrir válvula de alívio

                    config.bombaAtiva = false;

                    config.valvulaAberta = true;

                }

                

                if (alarmeAtivo == ALARMETEMPERATURAALTA) {

                    // Manter circulação mas reduzir operação

                    config.bombaAtiva = true;

                }

                

                // Alarme sonoro contínuo

                tone(PINBUZZER, 3000);

                break;

        }

        

        // Aplicar estados aos relés

        digitalWrite(PINRELEBOMBA, config.bombaAtiva);

        digitalWrite(PINRELEVALVULA, config.valvulaAberta);

    }

    

    void atualizarDisplay() {

        lcd.setCursor(0, 0);

        lcd.print("P:");

        lcd.print(dados.pressao1, 1);

        lcd.print("/");

        lcd.print(dados.pressao2, 1);

        lcd.print("bar ");

        

        lcd.setCursor(0, 1);

        lcd.print("T:");

        lcd.print(dados.temperatura1, 0);

        lcd.print("/");

        lcd.print(dados.temperatura2, 0);

        lcd.print((char)223);  // Símbolo de grau

        lcd.print("C   ");

        

        lcd.setCursor(0, 2);

        lcd.print("Vazao:");

        lcd.print(dados.vazao, 0);

        lcd.print(" L/min  ");

        

        lcd.setCursor(0, 3);

        switch (estadoAtual) {

            case ESTADOOK:

                lcd.print("Status: NORMAL      ");

                break;

            case ESTADOALERTA:

                lcd.print(" ALERTA         ");

                break;

            case ESTADOCRITICO:

                lcd.print("!!! CRITICO !!!     ");

                break;

            case ESTADOEMERGENCIA:

                lcd.print("### EMERGENCIA ###  ");

                break;

        }

    }

    

    void enviarDadosSerial() {

        // Formato JSON para integração com sistemas SCADA/supervisório

        Serial.print("{");

        Serial.print("\"timestamp\":");

        Serial.print(millis());

        Serial.print(",\"pressao1\":");

        Serial.print(dados.pressao1, 2);

        Serial.print(",\"pressao2\":");

        Serial.print(dados.pressao2, 2);

        Serial.print(",\"temp1\":");

        Serial.print(dados.temperatura1, 1);

        Serial.print(",\"temp2\":");

        Serial.print(dados.temperatura2, 1);

        Serial.print(",\"vazao\":");

        Serial.print(dados.vazao, 1);

        Serial.print(",\"fotocelulas\":[");

        for (int i = 0; i < 4; i++) {

            Serial.print(dados.fotocelula[i] ? "true" : "false");

            if (i < 3) Serial.print(",");

        }

        Serial.print("],\"estado\":");

        Serial.print(estadoAtual);

        Serial.print(",\"alarme\":");

        Serial.print(alarmeAtivo);

        Serial.print(",\"bomba\":");

        Serial.print(config.bombaAtiva ? "true" : "false");

        Serial.print(",\"valvula\":");

        Serial.print(config.valvulaAberta ? "true" : "false");

        Serial.println("}");

    }

    

    void carregarConfiguracao() {

        // Valores padrão

        config.limitesPressao[0] = PRESSAOMIN;

        config.limitesPressao[1] = PRESSAOMAX;

        config.limitesTemp[0] = TEMPMIN;

        config.limitesTemp[1] = TEMPMAX;

        config.limitesVazao[0] = VAZAOMIN;

        config.limitesVazao[1] = VAZAOMAX;

        config.alarmeAtivo = true;

        config.bombaAtiva = false;

        config.valvulaAberta = true;

    }

    

    void processarComandoSerial() {

        if (Serial.available()) {

            String comando = Serial.readStringUntil('\n');

            comando.trim();

            

            if (comando == "STATUS") {

                enviarDadosSerial();

            } else if (comando == "BOMBAON") {

                config.bombaAtiva = true;

                Serial.println("{\"ack\":\"BOMBAON\"}");

            } else if (comando == "BOMBAOFF") {

                config.bombaAtiva = false;

                Serial.println("{\"ack\":\"BOMBAOFF\"}");

            } else if (comando == "VALVULAON") {

                config.valvulaAberta = true;

                Serial.println("{\"ack\":\"VALVULAON\"}");

            } else if (comando == "VALVULAOFF") {

                config.valvulaAberta = false;

                Serial.println("{\"ack\":\"VALVULAOFF\"}");

            } else if (comando == "RESETALARME") {

                alarmeAtivo = ALARMENENHUM;

                estadoAtual = ESTADOOK;

                noTone(PINBUZZER);

                Serial.println("{\"ack\":\"RESETALARME\"}");

            }

        }

    }

};



// ============== INSTÂNCIA E LOOP PRINCIPAL ==============

MonitorTubulacao monitor;



void setup() {

    Serial.begin(115200);

    monitor.inicializar();

    Serial.println("{\"status\":\"Sistema iniciado\"}");

}



void loop() {

    unsigned long agora = millis();

    

    // Leitura de sensores em alta frequência

    if (agora - ultimaLeitura >= INTERVALOLEITURA) {

        ultimaLeitura = agora;

        monitor.lerSensores();

        estadoAtual = monitor.analisarDados();

        monitor.executarAcoes();

    }

    

    // Atualização do display em frequência menor

    if (agora - ultimoDisplay >= INTERVALODISPLAY) {

        ultimoDisplay = agora;

        monitor.atualizarDisplay();

    }

    

    // Log periódico

    if (agora - ultimoLog >= INTERVALOLOG) {

        ultimoLog = agora;

        monitor.enviarDadosSerial();

    }

    

    // Processar comandos

    monitor.processarComandoSerial();

}

`



Interface Web de Supervisão (HTML/JavaScript)



`html

<!DOCTYPE html>

<html lang="pt-BR">

<head>

    <meta charset="UTF-8">

    <meta name="viewport" content="width=device-width, initial-scale=1.0">

    <title>Monitor de Tubulação Industrial</title>

    <style>

        :root {

            --cor-ok: #2ecc71;

            --cor-alerta: #f39c12;

            --cor-critico: #e74c3c;

            --cor-fundo: #1a1a2e;

            --cor-painel: #16213e;

            --cor-texto: #eee;

        }

        

         {

            margin: 0;

            padding: 0;

            box-sizing: border-box;

        }

        

        body {

            font-family: 'Segoe UI', system-ui, sans-serif;

            background: var(--cor-fundo);

            color: var(--cor-texto);

            min-height: 100vh;

        }

        

        header {

            background: var(--cor-painel);

            padding: 1rem 2rem;

            display: flex;

            justify-content: space-between;

            align-items: center;

            border-bottom: 2px solid #0f3460;

        }

        

        header h1 {

            font-size: 1.5rem;

            display: flex;

            align-items: center;

            gap: 0.5rem;

        }

        

        .status-conexao {

            display: flex;

            align-items: center;

            gap: 0.5rem;

        }

        

        .led {

            width: 12px;

            height: 12px;

            border-radius: 50%;

            background: #666;

        }

        

        .led.conectado { background: var(--cor-ok); box-shadow: 0 0 10px var(--cor-ok); }

        .led.desconectado { background: var(--cor-critico); }

        

        .container {

            display: grid;

            grid-template-columns: repeat(auto-fit, minmax(300px, 1fr));

            gap: 1.5rem;

            padding: 1.5rem;

            max-width: 1600px;

            margin: 0 auto;

        }

        

        .painel {

            background: var(--cor-painel);

            border-radius: 12px;

            padding: 1.5rem;

            box-shadow: 0 4px 15px rgba(0,0,0,0.3);

        }

        

        .painel h2 {

            font-size: 1rem;

            color: #888;

            margin-bottom: 1rem;

            text-transform: uppercase;

            letter-spacing: 1px;

        }

        

        .gauge-container {

            display: flex;

            justify-content: center;

            margin: 1rem 0;

        }

        

        .gauge {

            position: relative;

            width: 150px;

            height: 150px;

        }

        

        .gauge svg {

            transform: rotate(-90deg);

        }

        

        .gauge-bg {

            fill: none;

            stroke: #333;

            stroke-width: 15;

        }

        

        .gauge-fill {

            fill: none;

            stroke-width: 15;

            stroke-linecap: round;

            transition: stroke-dashoffset 0.5s ease, stroke 0.3s;

        }

        

        .gauge-value {

            position: absolute;

            top: 50%;

            left: 50%;

            transform: translate(-50%, -50%);

            text-align: center;

        }

        

        .gauge-value .numero {

            font-size: 2rem;

            font-weight: bold;

        }

        

        .gauge-value .unidade {

            font-size: 0.8rem;

            color: #888;

        }

        

        .indicador-linear {

            background: #333;

            height: 20px;

            border-radius: 10px;

            overflow: hidden;

            margin: 1rem 0;

        }

        

        .indicador-linear .barra {

            height: 100%;

            border-radius: 10px;

            transition: width 0.3s ease, background 0.3s;

        }

        

        .indicador-info {

            display: flex;

            justify-content: space-between;

            font-size: 0.9rem;

            color: #888;

        }

        

        .fotocelulas-grid {

            display: grid;

            grid-template-columns: repeat(2, 1fr);

            gap: 1rem;

        }

        

        .fotocelula {

            background: #222;

            padding: 1rem;

            border-radius: 8px;

            text-align: center;

        }

        

        .fotocelula .icone {

            font-size: 2rem;

            margin-bottom: 0.5rem;

        }

        

        .fotocelula.ativo .icone {

            color: var(--cor-ok);

            animation: pulse 1s infinite;

        }

        

        .fotocelula.inativo .icone {

            color: #666;

        }

        

        @keyframes pulse {

            0%, 100% { opacity: 1; }

            50% { opacity: 0.5; }

        }

        

        .controles {

            display: grid;

            gap: 1rem;

        }

        

        .controle-item {

            display: flex;

            justify-content: space-between;

            align-items: center;

            padding: 1rem;

            background: #222;

            border-radius: 8px;

        }

        

        .switch {

            position: relative;

            width: 60px;

            height: 30px;

        }

        

        .switch input {

            opacity: 0;

            width: 0;

            height: 0;

        }

        

        .slider {

            position: absolute;

            cursor: pointer;

            top: 0;

            left: 0;

            right: 0;

            bottom: 0;

            background: #444;

            border-radius: 30px;

            transition: 0.3s;

        }

        

        .slider:before {

            position: absolute;

            content: "";

            height: 22px;

            width: 22px;

            left: 4px;

            bottom: 4px;

            background: white;

            border-radius: 50%;

            transition: 0.3s;

        }

        

        input:checked + .slider {

            background: var(--cor-ok);

        }

        

        input:checked + .slider:before {

            transform: translateX(30px);

        }

        

        .alarmes-lista {

            max-height: 200px;

            overflow-y: auto;

        }

        

        .alarme-item {

            padding: 0.75rem;

            border-left: 3px solid;

            margin-bottom: 0.5rem;

            background: #222;

            border-radius: 0 8px 8px 0;

        }

        

        .alarme-item.alerta { border-color: var(--cor-alerta); }

        .alarme-item.critico { border-color: var(--cor-critico); }

        

        .alarme-item .hora {

            font-size: 0.75rem;

            color: #666;

        }

        

        .status-geral {

            grid-column: 1 / -1;

            text-align: center;

            padding: 2rem;

        }

        

        .status-geral.ok { background: linear-gradient(135deg, #1a472a, #2ecc71); }

        .status-geral.alerta { background: linear-gradient(135deg, #4a3500, #f39c12); }

        .status-geral.critico { background: linear-gradient(135deg, #4a0e0e, #e74c3c); }

        

        .status-geral h2 {

            color: white;

            font-size: 2rem;

            margin-bottom: 0.5rem;

        }

        

        .grafico-container {

            height: 200px;

            position: relative;

        }

        

        canvas {

            width: 100% !important;

            height: 100% !important;

        }

    </style>

</head>

<body>

    <header>

        <h1>🏭 Monitor de Tubulação Industrial</h1>

        <div class="status-conexao">

            <div class="led" id="ledConexao"></div>

            <span id="statusTexto">Conectando...</span>

        </div>

    </header>

    

    <div class="container">

        <!-- Status Geral -->

        <div class="painel status-geral ok" id="statusGeral">

            <h2>SISTEMA NORMAL</h2>

            <p>Todos os parâmetros dentro dos limites</p>

        </div>

        

        <!-- Pressão -->

        <div class="painel">

            <h2>📊 Pressão</h2>

            <div style="display: flex; justify-content: space-around;">

                <div class="gauge-container">

                    <div class="gauge">

                        <svg viewBox="0 0 100 100">

                            <circle class="gauge-bg" cx="50" cy="50" r="40"/>

                            <circle class="gauge-fill" id="gaugePressao1" cx="50" cy="50" r="40" 

                                    stroke-dasharray="251.2" stroke-dashoffset="251.2"/>

                        </svg>

                        <div class="gauge-value">

                            <div class="numero" id="valorPressao1">0.0</div>

                            <div class="unidade">bar (S1)</div>

                        </div>

                    </div>

                </div>

                <div class="gauge-container">

                    <div class="gauge">

                        <svg viewBox="0 0 100 100">

                            <circle class="gauge-bg" cx="50" cy="50" r="40"/>

                            <circle class="gauge-fill" id="gaugePressao2" cx="50" cy="50" r="40" 

                                    stroke-dasharray="251.2" stroke-dashoffset="251.2"/>

                        </svg>

                        <div class="gauge-value">

                            <div class="numero" id="valorPressao2">0.0</div>

                            <div class="unidade">bar (S2)</div>

                        </div>

                    </div>

                </div>

            </div>

            <div class="indicador-info">

                <span>Min: 2 bar</span>

                <span>Max: 10 bar</span>

            </div>

        </div>

        

        <!-- Temperatura -->

        <div class="painel">

            <h2>🌡️ Temperatura</h2>

            <div style="display: flex; justify-content: space-around;">

                <div class="gauge-container">

                    <div class="gauge">

                        <svg viewBox="0 0 100 100">

                            <circle class="gauge-bg" cx="50" cy="50" r="40"/>

                            <circle class="gauge-fill" id="gaugeTemp1" cx="50" cy="50" r="40" 

                                    stroke-dasharray="251.2" stroke-dashoffset="251.2"/>

                        </svg>

                        <div class="gauge-value">

                            <div class="numero" id="valorTemp1">0</div>

                            <div class="unidade">°C (S1)</div>

                        </div>

                    </div>

                </div>

                <div class="gauge-container">

                    <div class="gauge">

                        <svg viewBox="0 0 100 100">

                            <circle class="gauge-bg" cx="50" cy="50" r="40"/>

                            <circle class="gauge-fill" id="gaugeTemp2" cx="50" cy="50" r="40" 

                                    stroke-dasharray="251.2" stroke-dashoffset="251.2"/>

                        </svg>

                        <div class="gauge-value">

                            <div class="numero" id="valorTemp2">0</div>

                            <div class="unidade">°C (S2)</div>

                        </div>

                    </div>

                </div>

            </div>

            <div class="indicador-info">

                <span>Min: 5°C</span>

                <span>Max: 80°C</span>

            </div>

        </div>

        

        <!-- Vazão -->

        <div class="painel">

            <h2>💧 Vazão</h2>

            <div class="gauge-container">

                <div class="gauge">

                    <svg viewBox="0 0 100 100">

                        <circle class="gauge-bg" cx="50" cy="50" r="40"/>

                        <circle class="gauge-fill" id="gaugeVazao" cx="50" cy="50" r="40" 

                                stroke-dasharray="251.2" stroke-dashoffset="251.2"/>

                    </svg>

                    <div class="gauge-value">

                        <div class="numero" id="valorVazao">0</div>

                        <div class="unidade">L/min</div>

                    </div>

                </div>

            </div>

            <div class="indicador-linear">

                <div class="barra" id="barraVazao" style="width: 0%"></div>

            </div>

            <div class="indicador-info">

                <span>Min: 10 L/min</span>

                <span>Max: 500 L/min</span>

            </div>

        </div>

        

        <!-- Fotocélulas -->

        <div class="painel">

            <h2>👁️ Fotocélulas</h2>

            <div class="fotocelulas-grid">

                <div class="fotocelula inativo" id="foto1">

                    <div class="icone">◉</div>

                    <div>Fluxo 1</div>

                </div>

                <div class="fotocelula inativo" id="foto2">

                    <div class="icone">◉</div>

                    <div>Fluxo 2</div>

                </div>

                <div class="fotocelula inativo" id="foto3">

                    <div class="icone">◉</div>

                    <div>Vazamento 1</div>

                </div>

                <div class="fotocelula inativo" id="foto4">

                    <div class="icone">◉</div>

                    <div>Vazamento 2</div>

                </div>

            </div>

        </div>

        

        <!-- Controles -->

        <div class="painel">

            <h2>⚙️ Controles</h2>

            <div class="controles">

                <div class="controle-item">

                    <span>💨 Bomba</span>

                    <label class="switch">

                        <input type="checkbox" id="switchBomba" onchange="enviarComando('BOMBA')">

                        <span class="slider"></span>

                    </label>

                </div>

                <div class="controle-item">

                    <span>🔧 Válvula</span>

                    <label class="switch">

                        <input type="checkbox" id="switchValvula" onchange="enviarComando('VALVULA')">

                        <span class="slider"></span>

                    </label>

                </div>

                <div class="controle-item">

                    <span>🔔 Alarme</span>

                    <button onclick="enviarComando('RESETALARME')" 

                            style="padding: 0.5rem 1rem; background: #e74c3c; border: none; 

                                   color: white; border-radius: 5px; cursor: pointer;">

                        Reset

                    </button>

                </div>

            </div>

        </div>

        

        <!-- Alarmes -->

        <div class="painel">

            <h2>🚨 Histórico de Alarmes</h2>

            <div class="alarmes-lista" id="listaAlarmes">

                <div class="alarme-item alerta">

                    <strong>Pressão elevada</strong>

                    <div class="hora">Aguardando conexão...</div>

                </div>

            </div>

        </div>

        

        <!-- Gráfico de Tendência -->

        <div class="painel" style="grid-column: span 2;">

            <h2>📈 Tendência (últimos 5 min)</h2>

            <div class="grafico-container">

                <canvas id="graficoTendencia"></canvas>

            </div>

        </div>

    </div>



    <script src="https://cdn.jsdelivr.net/npm/chart.js"></script>

    <script>

        // Configuração

        const CONFIG = {

            wsUrl: 'ws://localhost:8080', // Ajustar para o servidor real

            pressaoMax: 15,

            tempMax: 100,

            vazaoMax: 600,

            historicoMax: 60

        };

        

        // Estado global

        let ws = null;

        let historico = {

            labels: [],

            pressao: [],

            temperatura: [],

            vazao: []

        };

        let chart = null;

        

        // Inicialização do gráfico

        function inicializarGrafico() {

            const ctx = document.getElementById('graficoTendencia').getContext('2d');

            chart = new Chart(ctx, {

                type: 'line',

                data: {

                    labels: historico.labels,

                    datasets: [

                        {

                            label: 'Pressão (bar)',

                            data: historico.pressao,

                            borderColor: '#3498db',

                            backgroundColor: 'rgba(52, 152, 219, 0.1)',

                            tension: 0.3,

                            fill: true

                        },

                        {

                            label: 'Temperatura (°C)',

                            data: historico.temperatura,

                            borderColor: '#e74c3c',

                            backgroundColor: 'rgba(231, 76, 60, 0.1)',

                            tension: 0.3,

                            fill: true

                        },

                        {

                            label: 'Vazão (L/min ÷10)',

                            data: historico.vazao,

                            borderColor: '#2ecc71',

                            backgroundColor: 'rgba(46, 204, 113, 0.1)',

                            tension: 0.3,

                            fill: true

                        }

                    ]

                },

                options: {

                    responsive: true,

                    maintainAspectRatio: false,

                    plugins: {

                        legend: {

                            labels: { color: '#888' }

                        }

                    },

                    scales: {

                        x: {

                            grid: { color: '#333' },

                            ticks: { color: '#888' }

                        },

                        y: {

                            grid: { color: '#333' },

                            ticks: { color: '#888' }

                        }

                    }

                }

            });

        }

        

        // Atualizar gauge circular

        function atualizarGauge(elementoId, valor, maximo, valorElemento) {

            const gauge = document.getElementById(elementoId);

            const valorEl = document.getElementById(valorElemento);

            

            const percentual = Math.min(valor / maximo, 1);

            const circumference = 251.2;

            const offset = circumference  (1 - percentual);

            

            gauge.style.strokeDashoffset = offset;

            

            // Cor baseada no valor

            if (percentual > 0.8) {

                gauge.style.stroke = '#e74c3c';

            } else if (percentual > 0.6) {

                gauge.style.stroke = '#f39c12';

            } else {

                gauge.style.stroke = '#2ecc71';

            }

            

            valorEl.textContent = valor.toFixed(1);

        }

        

        // Processar dados recebidos

        function processarDados(dados) {

            // Atualizar pressão

            atualizarGauge('gaugePressao1', dados.pressao1, CONFIG.pressaoMax, 'valorPressao1');

            atualizarGauge('gaugePressao2', dados.pressao2, CONFIG.pressaoMax, 'valorPressao2');

            

            // Atualizar temperatura

            atualizarGauge('gaugeTemp1', dados.temp1, CONFIG.tempMax, 'valorTemp1');

            atualizarGauge('gaugeTemp2', dados.temp2, CONFIG.tempMax, 'valorTemp2');

            

            // Atualizar vazão

            atualizarGauge('gaugeVazao', dados.vazao, CONFIG.vazaoMax, 'valorVazao');

            const percentualVazao = (dados.vazao / CONFIG.vazaoMax)  100;

            const barraVazao = document.getElementById('barraVazao');

            barraVazao.style.width = ${percentualVazao}%;

            barraVazao.style.background = percentualVazao > 80 ? '#e74c3c' : 

                                          percentualVazao > 60 ? '#f39c12' : '#2ecc71';

            

            // Atualizar fotocélulas

            dados.fotocelulas.forEach((ativo, i) => {

                const el = document.getElementById(foto${i + 1});

                el.className = fotocelula ${ativo ? 'ativo' : 'inativo'};

            });

            

            // Atualizar controles

            document.getElementById('switchBomba').checked = dados.bomba;

            document.getElementById('switchValvula').checked = dados.valvula;

            

            // Atualizar status geral

            const statusEl = document.getElementById('statusGeral');

            statusEl.className = 'painel status-geral';

            

            switch(dados.estado) {

                case 0:

                    statusEl.classList.add('ok');

                    statusEl.innerHTML = '<h2>SISTEMA NORMAL</h2><p>Todos os parâmetros dentro dos limites</p>';

                    break;

                case 1:

                    statusEl.classList.add('alerta');

                    statusEl.innerHTML = '<h2>⚠️ ALERTA</h2><p>Parâmetros fora do normal</p>';

                    break;

                case 2:

                case 3:

                    statusEl.classList.add('critico');

                    statusEl.innerHTML = '<h2>🚨 CRÍTICO</h2><p>Ação imediata necessária!</p>';

                    break;

            }

            

            // Adicionar ao histórico do gráfico

            const agora = new Date().toLocaleTimeString('pt-BR', {hour: '2-digit', minute: '2-digit', second: '2-digit'});

            historico.labels.push(agora);

            historico.pressao.push((dados.pressao1 + dados.pressao2) / 2);

            historico.temperatura.push((dados.temp1 + dados.temp2) / 2);

            historico.vazao.push(dados.vazao / 10); // Dividir por 10 para escala

            

            // Limitar tamanho do histórico

            if (historico.labels.length > CONFIG.historicoMax) {

                historico.labels.shift();

                historico.pressao.shift();

                historico.temperatura.shift();

                historico.vazao.shift();

            }

            

            // Atualizar gráfico

            if (chart) {

                chart.update('none');

            }

            

            // Adicionar alarme se necessário

            if (dados.alarme > 0) {

                adicionarAlarme(dados.alarme);

            }

        }

        

        // Adicionar alarme à lista

        function adicionarAlarme(tipo) {

            const tipos = {

                1: 'Pressão alta',

                2: 'Pressão baixa',

                3: 'Temperatura alta',

                4: 'Vazão baixa',

                5: 'Vazão alta',

                6: 'Obstrução detectada',

                7: 'Vazamento detectado'

            };

            

            const lista = document.getElementById('listaAlarmes');

            const classe = tipo >= 6 ? 'critico' : 'alerta';

            const hora = new Date().toLocaleTimeString('pt-BR');

            

            const alarmeHtml = 

                <div class="alarme-item ${classe}">

                    <strong>${tipos[tipo] || 'Alarme desconhecido'}</strong>

                    <div class="hora">${hora}</div>

                </div>

            ;

            

            lista.insertAdjacentHTML('afterbegin', alarmeHtml);

            

            // Limitar quantidade de alarmes exibidos

            while (lista.children.length > 10) {

                lista.lastChild.remove();

            }

        }

        

        // Enviar comando

        function enviarComando(tipo) {

            if (!ws || ws.readyState !== WebSocket.OPEN) {

                console.error('WebSocket não conectado');

                return;

            }

            

            let comando;

            switch(tipo) {

                case 'BOMBA':

                    comando = document.getElementById('switchBomba').checked ? 'BOMBAON' : 'BOMBAOFF';

                    break;

                case 'VALVULA':

                    comando = document.getElementById('switchValvula').checked ? 'VALVULAON' : 'VALVULAOFF';

                    break;

                default:

                    comando = tipo;

            }

            

            ws.send(comando);

        }

        

        // Conectar WebSocket

        function conectar() {

            ws = new WebSocket(CONFIG.wsUrl);

            

            ws.onopen = () => {

                document.getElementById('ledConexao').className = 'led conectado';

                document.getElementById('statusTexto').textContent = 'Conectado';

            };

            

            ws.onmessage = (evento) => {

                try {

                    const dados = JSON.parse(evento.data);

                    processarDados(dados);

                } catch (e) {

                    console.error('Erro ao processar dados:', e);

                }

            };

            

            ws.onclose = () => {

                document.getElementById('ledConexao').className = 'led desconectado';

                document.getElementById('statusTexto').textContent = 'Desconectado';

                

                // Reconectar após 3 segundos

                setTimeout(conectar, 3000);

            };

            

            ws.onerror = (erro) => {

                console.error('Erro WebSocket:', erro);

            };

        }

        

        // Simulação de dados (remover em produção)

        function simularDados() {

            const dadosSimulados = {

                timestamp: Date.now(),

                pressao1: 5 + Math.random()  3,

                pressao2: 5 + Math.random()  3,

                temp1: 40 + Math.random()  20,

                temp2: 40 + Math.random()  20,

                vazao: 100 + Math.random()  200,

                fotocelulas: [

                    Math.random() > 0.5,

                    Math.random() > 0.5,

                    Math.random() > 0.9,

                    Math.random() > 0.9

                ],

                estado: Math.random() > 0.9 ? 1 : 0,

                alarme: Math.random() > 0.95 ? Math.floor(Math.random()  7) + 1 : 0,

                bomba: true,

                valvula: true

            };

            

            processarDados(dadosSimulados);

        }

        

        // Inicialização

        document.addEventListener('DOMContentLoaded', () => {

            inicializarGrafico();

            

            // Para produção, descomentar a linha abaixo e remover a simulação

            // conectar();

            

            // Simulação (remover em produção)

            document.getElementById('ledConexao').className = 'led conectado';

            document.getElementById('statusTexto').textContent = 'Simulação';

            setInterval(simularDados, 1000);

        });

    </script>

</body>

</html>

`



Servidor Bridge (Python)



Este servidor faz a ponte entre a comunicação serial do microcontrolador e a interface web via WebSocket:



`python

#!/usr/bin/env python3

"""

Servidor Bridge - Comunicação Serial <-> WebSocket

Para sistema de monitoramento de tubulação industrial

"""



import asyncio

import json

import logging

from datetime import datetime

from typing import Set



import serial

import serial.tools.listports

import websockets



Configuração de logging

logging.basicConfig(

    level=logging.INFO,

    format='%(asctime)s - %(levelname)s - %(message)s'

)

logger = logging.getLogger(name)



class SerialBridge:

    """Gerencia comunicação serial com o microcontrolador."""

    

    def init(self, port: str = None, baudrate: int = 115200):

        self.port = port

        self.baudrate = baudrate

        self.serialconn = None

        self.connected = False

    

    def autodetectport(self) -> str | None:

        """Detecta automaticamente a porta do Arduino/ESP32."""

        ports = serial.tools.listports.comports()

        for port in ports:

            # Procura por identificadores comuns de Arduino/ESP32

            if any(id in port.description.lower() for id in ['arduino', 'esp32', 'ch340', 'cp210']):

                logger.info(f"Dispositivo encontrado: {port.device} - {port.description}")

                return port.device

        return None

    

    def connect(self) -> bool:

        """Estabelece conexão serial."""

        try:

            if not self.port:

                self.port = self.autodetectport()

                if not self.port:

                    logger.error("Nenhum dispositivo encontrado")

                    return False

            

            self.serialconn = serial.Serial(

                port=self.port,

                baudrate=self.baudrate,

                timeout=1

            )

            self.connected = True

            logger.info(f"Conectado a {self.port}")

            return True

            

        except serial.SerialException as e:

            logger.error(f"Erro ao conectar: {e}")

            return False

    

    def disconnect(self):

        """Encerra conexão serial."""

        if self.serialconn and self.serialconn.isopen:

            self.serialconn.close()

            self.connected = False

            logger.info("Conexão serial encerrada")

    

    def readdata(self) -> dict | None:

        """Lê dados do microcontrolador."""

        if not self.connected or not self.serialconn:

            return None

        

        try:

            if self.serialconn.inwaiting > 0:

                line = self.serialconn.readline().decode('utf-8').strip()

                if line.startswith('{') and line.endswith('}'):

                    return json.loads(line)

        except (json.JSONDecodeError, UnicodeDecodeError) as e:

            logger.warning(f"Erro ao decodificar dados: {e}")

        except serial.SerialException as e:

            logger.error(f"Erro de comunicação serial: {e}")

            self.connected = False

        

        return None

    

    def sendcommand(self, command: str) -> bool:

        """Envia comando para o microcontrolador."""

        if not self.connected or not self.serialconn:

            return False

        

        try:

            self.serialconn.write(f"{command}\n".encode('utf-8'))

            logger.info(f"Comando enviado: {command}")

            return True

        except serial.SerialException as e:

            logger.error(f"Erro ao enviar comando: {e}")

            return False



class DataLogger:

    """Registra dados para análise histórica."""

    

    def init(self, filename: str = "dadostubulacao.json"):

        self.filename = filename

        self.buffer: list[dict] = []

        self.buffermax = 100

    

    def log(self, data: dict):

        """Adiciona dados ao buffer e persiste periodicamente."""

        data['loggedat'] = datetime.now().isoformat()

        self.buffer.append(data)

        

        if len(self.buffer) >= self.buffermax:

            self.flush()

    

    def flush(self):

        """Persiste dados em disco."""

        if not self.buffer:

            return

        

        try:

            # Append ao arquivo existente

            with open(self.filename, 'a') as f:

                for entry in self.buffer:

                    f.write(json.dumps(entry) + '\n')

            

            logger.info(f"{len(self.buffer)} registros salvos")

            self.buffer.clear()

            

        except IOError as e:

            logger.error(f"Erro ao salvar dados: {e}")



class WebSocketServer:

    """Servidor WebSocket para interface web."""

    

    def init(self, host: str = "0.0.0.0", port: int = 8080):

        self.host = host

        self.port = port

        self.clients: Set[websockets.WebSocketServerProtocol] = set()

        self.serialbridge = SerialBridge()

        self.datalogger = DataLogger()

        self.running = False

    

    async def registerclient(self, websocket):

        """Registra novo cliente WebSocket."""

        self.clients.add(websocket)

        logger.info(f"Cliente conectado. Total: {len(self.clients)}")

    

    async def unregisterclient(self, websocket):

        """Remove cliente WebSocket."""

        self.clients.discard(websocket)

        logger.info(f"Cliente desconectado. Total: {len(self.clients)}")

    

    async def broadcast(self, message: str):

        """Envia mensagem para todos os clientes."""

        if self.clients:

            await asyncio.gather(

                [client.send(message) for client in self.clients],

                returnexceptions=True

            )

    

    async def handleclient(self, websocket, path):

        """Gerencia conexão de um cliente."""

        await self.registerclient(websocket)

        

        try:

            async for message in websocket:

                # Processa comandos do cliente

                message = message.strip()

                logger.info(f"Comando recebido: {message}")

                

                if self.serialbridge.sendcommand(message):

                    await websocket.send(json.dumps({

                        "ack": message,

                        "status": "ok"

                    }))

                else:

                    await websocket.send(json.dumps({

                        "ack": message,

                        "status": "error",

                        "message": "Falha ao enviar comando"

                    }))

                    

        except websockets.ConnectionClosed:

            pass

        finally:

            await self.unregisterclient(websocket)

    

    async def serialreader(self):

        """Loop de leitura serial assíncrono."""

        while self.running:

            if not self.serialbridge.connected:

                if not self.serialbridge.connect():

                    await asyncio.sleep(5)

                    continue

            

            data = self.serialbridge.readdata()

            if data:

                # Log dos dados

                self.datalogger.log(data)

                

                # Broadcast para clientes WebSocket

                await self.broadcast(json.dumps(data))

            

            await asyncio.sleep(0.1)

    

    async def start(self):

        """Inicia o servidor."""

        self.running = True

        

        # Conectar serial

        self.serialbridge.connect()

        

        # Iniciar servidor WebSocket

        server = await websockets.serve(

            self.handleclient,

            self.host,

            self.port

        )

        

        logger.info(f"Servidor WebSocket iniciado em ws://{self.host}:{self.port}")

        

        # Iniciar leitor serial

        readertask = asyncio.createtask(self.serialreader())

        

        try:

            await asyncio.gather(

                server.waitclosed(),

                readertask

            )

        except asyncio.CancelledError:

            pass

        finally:

            self.running = False

            self.serialbridge.disconnect()

            self.data_logger.flush()



async def main():

    """Função principal."""

    server = WebSocketServer()

    

    try:

        await server.start()

    except KeyboardInterrupt:

        logger.info("Servidor encerrado pelo usuário")



if name == "main":

    asyncio.run(main())

`



Esquema de Conexões



| Componente | Pino Microcontrolador | Observação |

|------------|----------------------|------------|

| Sensor Pressão 1 | A0 | 4-20mA com resistor 250Ω |

| Sensor Pressão 2 | A1 | 4-20mA com resistor 250Ω |

| Sensor Temperatura 1 | A2 | PT100 com amplificador |

| Sensor Temperatura 2 | A3 | PT100 com amplificador |

| Sensor Vazão | A4 | 0-5V proporcional |

| Fotocélula 1 | D2 | NPN, pull-up interno |

| Fotocélula 2 | D3 | NPN, pull-up interno |

| Fotocélula 3 | D4 | NPN, pull-up interno |

| Fotocélula 4 | D5 | NPN, pull-up interno |

| Relé Bomba | D6 | Via driver ULN2003 |

| Relé Válvula | D7 | Via driver ULN2003 |

| Buzzer | D8 | Piezo 5V |

| LED Verde | D9 | Resistor 220Ω |

| LED Amarelo | D10 | Resistor 220Ω |

| LED Vermelho | D11 | Resistor 220Ω |

| LCD I2C SDA | A4/SDA | Display 20x4 |

| LCD I2C SCL | A5/SCL | Display 20x4 |
