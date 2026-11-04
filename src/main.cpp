#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <Preferences.h>

// ===================== PINOS =====================
#define STEP_PIN 32
#define DIR_PIN 33
#define EN_PIN -1 // Pino ENABLE do A4988 (LOW = ligado). Use -1 se não conectado.

// ===================== SENSORES HALL 49E =====================
// Todos no ADC1 (funcionam junto com o Wi-Fi). GPIO 34, 35, 36 (VP) e 39 (VN) são só entrada.
#define NUM_SENS 4
const uint8_t PINOS_SENS[NUM_SENS] = {36, 39, 34, 35}; // S1=VP, S2=VN, S3=34, S4=35

#define LIMIAR_PADRAO 150   // variação (contagens ADC 12 bits) que caracteriza tombamento
#define AMOSTRAS_LEITURA 8  // média de leituras por sensor a cada ciclo
#define INTERVALO_SENS_MS 5 // intervalo entre ciclos de leitura
#define CONFIRMACOES 3      // ciclos seguidos acima do limiar para confirmar (anti-ruído)
#define CONFIRMA_RETORNO 40 // ciclos seguidos normais para liberar novo registro (~200 ms)
#define HISTERESE 0.6f      // volta ao normal quando a variação cai abaixo de 60% do limiar
#define MAX_EVENTOS 50      // eventos mantidos na memória / mostrados na página
#define ARQUIVO_LOG "/tombamentos.csv"
#define CABECALHO_LOG "seq,boot,ms,sensor,passo,angulo,v1,v2,v3,v4,d1,d2,d3,d4,media,mediana,desvio"
#define TAMANHO_MAX_LOG 60000 // acima disso o arquivo é compactado na inicialização

// ===================== MOTOR =====================

// Sentido padrão (a chave no site altera e fica salva na memória)
#define INVERTER_DIRECAO false

// Valores padrão. Podem ser alterados na aba "Motor" do site e ficam salvos na memória.
#define PASSOS_MOTOR_PADRAO 200
#define MICROPASSO_PADRAO 16
#define DENTES_PINHAO_PADRAO 10 // engrenagem no eixo do motor
#define DENTES_COROA_PADRAO 38  // engrenagem da plataforma

#define ANGULO_MIN 0.0
#define ANGULO_MAX 90.0 // ângulo da PLATAFORMA (coroa)

// Período entre passos (µs). Começa lento, acelera até o cruzeiro e desacelera no final.
#define PERIODO_INICIAL_PADRAO 2000
#define PERIODO_CRUZEIRO_PADRAO 800
#define ACELERACAO_US_PADRAO 4 // µs removidos do período a cada passo

// Desliga o driver após ficar parado (ms). 0 = mantém sempre ligado (mantém o torque).
#define TIMEOUT_DESLIGAR_MS 0

// ===================== WIFI =====================
const char *ssid = "ESP32-MOTOR";
const char *password = "12345678";
WebServer server(80);

// ===================== ESTADO =====================
float anguloDestino = 0.0; // alvo em graus da plataforma (acumula incrementos finos)
volatile long passoAtual = 0;
long passoDestino = 0;
bool movendo = false;
bool inverterDirecao = INVERTER_DIRECAO;
Preferences prefs;
bool ultimaDirSobe = true;
long passosRampa = 0;
uint32_t proximoPasso = 0;
uint32_t ultimoMovimento = 0;

// ---- Configuração do motor / transmissão (ajustável pelo site) ----
int passosMotor = PASSOS_MOTOR_PADRAO;
int microPasso = MICROPASSO_PADRAO;
int dentesPinhao = DENTES_PINHAO_PADRAO;
int dentesCoroa = DENTES_COROA_PADRAO;
long periodoInicial = PERIODO_INICIAL_PADRAO;
long periodoCruzeiro = PERIODO_CRUZEIRO_PADRAO;
long aceleracaoUs = ACELERACAO_US_PADRAO;
double grausPorPasso = 0; // graus da PLATAFORMA por micropasso

// ---- Sensores / tombamento ----
struct Evento
{
    uint32_t seq;
    uint16_t boot;                // número da inicialização em que ocorreu
    uint32_t ms;                  // millis() desde a inicialização
    uint8_t sensor;               // sensor que disparou o tombamento (0..3)
    long passo;                   // posição do motor (micropassos) no momento
    float angulo;                 // ângulo da plataforma no momento
    int16_t v[NUM_SENS];          // leitura ADC dos 4 sensores no momento
    int16_t d[NUM_SENS];          // variação (leitura - repouso) dos 4 sensores
    float media, mediana, desvio; // estatísticas das 4 variações
};

Evento hist[MAX_EVENTOS];
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t proxSeq = 0; // próximo número de evento
uint32_t primeiroSeq = 0;      // primeiro evento válido (muda ao limpar o histórico)
uint32_t gravadoAte = 0;       // próximos eventos a gravar no arquivo
uint16_t bootId = 0;

volatile int sensVal[NUM_SENS] = {0};
volatile int sensBase[NUM_SENS] = {2048, 2048, 2048, 2048};
volatile bool sensTomb[NUM_SENS] = {false};
volatile int limiar = LIMIAR_PADRAO;

// ===================== CONVERSÕES =====================
void recalcularGeometria()
{
    // graus da plataforma por micropasso = 360 / (passos do motor por volta × relação)
    grausPorPasso = 360.0 / ((double)passosMotor * microPasso * dentesCoroa / dentesPinhao);
}

long grausParaPassos(float g)
{
    g = constrain(g, ANGULO_MIN, ANGULO_MAX);
    return lround(g / grausPorPasso);
}

float passosParaGraus(long p) { return p * grausPorPasso; }

// ===================== CONTROLE DO MOTOR =====================
void habilitarDriver(bool on)
{
#if EN_PIN >= 0
    digitalWrite(EN_PIN, on ? LOW : HIGH);
#endif
}

void definirAngulo(float g)
{
    anguloDestino = constrain(g, ANGULO_MIN, ANGULO_MAX);
    passoDestino = grausParaPassos(anguloDestino);
}

void parar()
{
    passoDestino = passoAtual;
    anguloDestino = passosParaGraus(passoAtual);
}

// Executa no máximo um passo por chamada, sem bloquear o servidor web.
void atualizarMotor()
{
    uint32_t agora = micros();

    if (passoAtual == passoDestino)
    {
        if (movendo)
        {
            movendo = false;
            ultimoMovimento = millis();
        }
        if (TIMEOUT_DESLIGAR_MS && millis() - ultimoMovimento > TIMEOUT_DESLIGAR_MS)
            habilitarDriver(false);
        return;
    }

    if ((int32_t)(agora - proximoPasso) < 0)
        return;

    bool sobe = passoDestino > passoAtual;

    if (!movendo || sobe != ultimaDirSobe)
    {
        habilitarDriver(true);
        digitalWrite(DIR_PIN, (sobe != inverterDirecao) ? HIGH : LOW);
        delayMicroseconds(5);
        ultimaDirSobe = sobe;
        passosRampa = 0;
        movendo = true;
    }

    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(5);
    digitalWrite(STEP_PIN, LOW);

    passoAtual += sobe ? 1 : -1;

    // Rampa trapezoidal: acelera pelo início e desacelera perto do destino
    long restantes = labs(passoDestino - passoAtual);
    long n = min(passosRampa, restantes);
    long periodo = periodoInicial - n * aceleracaoUs;
    if (periodo < periodoCruzeiro)
        periodo = periodoCruzeiro;

    passosRampa++;
    proximoPasso = agora + periodo;
}

// ===================== SENSORES / TOMBAMENTO =====================
int lerSensor(uint8_t i)
{
    long soma = 0;
    for (int n = 0; n < AMOSTRAS_LEITURA; n++)
        soma += analogRead(PINOS_SENS[i]);
    return soma / AMOSTRAS_LEITURA;
}

// Define a leitura atual como "repouso" (sem tombamento) e salva na memória.
void calibrarSensores()
{
    const int N = 64;
    long soma[NUM_SENS] = {0};
    for (int n = 0; n < N; n++)
    {
        for (uint8_t i = 0; i < NUM_SENS; i++)
            soma[i] += lerSensor(i);
        delay(2);
    }
    for (uint8_t i = 0; i < NUM_SENS; i++)
    {
        sensBase[i] = soma[i] / N;
        sensVal[i] = sensBase[i];
        sensTomb[i] = false;
        prefs.putInt((String("b") + i).c_str(), sensBase[i]);
    }
}

// Média, mediana e desvio padrão (populacional) das variações dos sensores
void estatisticas(const int16_t *d, float &media, float &mediana, float &desvio)
{
    float soma = 0;
    int16_t o[NUM_SENS];
    for (uint8_t i = 0; i < NUM_SENS; i++)
    {
        soma += d[i];
        o[i] = d[i];
    }
    media = soma / NUM_SENS;

    for (uint8_t i = 1; i < NUM_SENS; i++) // ordenação simples (4 elementos)
    {
        int16_t x = o[i];
        int j = i - 1;
        while (j >= 0 && o[j] > x)
        {
            o[j + 1] = o[j];
            j--;
        }
        o[j + 1] = x;
    }
    mediana = (o[(NUM_SENS - 1) / 2] + o[NUM_SENS / 2]) / 2.0f;

    float var = 0;
    for (uint8_t i = 0; i < NUM_SENS; i++)
        var += (d[i] - media) * (d[i] - media);
    desvio = sqrtf(var / NUM_SENS);
}

// Registra o tombamento do sensor s junto com a "foto" dos 4 sensores no instante
void registrarEvento(uint8_t s)
{
    Evento e;
    e.boot = bootId;
    e.ms = millis();
    e.sensor = s;
    long p = passoAtual;
    e.passo = p;
    e.angulo = passosParaGraus(p);
    for (uint8_t i = 0; i < NUM_SENS; i++)
    {
        e.v[i] = sensVal[i];
        e.d[i] = sensVal[i] - sensBase[i];
    }
    estatisticas(e.d, e.media, e.mediana, e.desvio);

    portENTER_CRITICAL(&mux);
    e.seq = proxSeq;
    hist[proxSeq % MAX_EVENTOS] = e;
    proxSeq = proxSeq + 1;
    portEXIT_CRITICAL(&mux);
}

// Roda no core 0 (junto do Wi-Fi) para não atrasar os pulsos do motor no core 1
void tarefaSensores(void *)
{
    uint8_t contTomba[NUM_SENS] = {0};
    uint8_t contVolta[NUM_SENS] = {0};
    int filtro[NUM_SENS];
    for (uint8_t i = 0; i < NUM_SENS; i++)
        filtro[i] = sensBase[i];

    for (;;)
    {
        int lim = limiar;
        for (uint8_t i = 0; i < NUM_SENS; i++)
        {
            int v = lerSensor(i);
            filtro[i] = (filtro[i] * 3 + v) / 4; // filtro leve contra ruído
            sensVal[i] = filtro[i];

            int delta = filtro[i] - sensBase[i];
            int absDelta = abs(delta);

            if (!sensTomb[i])
            {
                if (absDelta >= lim)
                {
                    if (++contTomba[i] >= CONFIRMACOES)
                    {
                        sensTomb[i] = true; // TOMBAMENTO
                        contTomba[i] = 0;
                        contVolta[i] = 0;
                        registrarEvento(i);
                    }
                }
                else
                    contTomba[i] = 0;
            }
            else
            {
                if (absDelta < lim * HISTERESE)
                {
                    if (++contVolta[i] >= CONFIRMA_RETORNO)
                    {
                        sensTomb[i] = false; // voltou ao normal, rearma
                        contVolta[i] = 0;
                    }
                }
                else
                    contVolta[i] = 0;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(INTERVALO_SENS_MS));
    }
}

// ===================== REGISTRO EM ARQUIVO =====================
void escreverEvento(File &f, const Evento &e)
{
    f.printf("%lu,%u,%lu,%u,%ld,%.2f,%d,%d,%d,%d,%d,%d,%d,%d,%.1f,%.1f,%.1f\n",
             (unsigned long)e.seq, e.boot, (unsigned long)e.ms, e.sensor + 1, e.passo, e.angulo,
             e.v[0], e.v[1], e.v[2], e.v[3], e.d[0], e.d[1], e.d[2], e.d[3],
             e.media, e.mediana, e.desvio);
}

// Grava no LittleFS os eventos novos (só com o motor parado, para não atrapalhar os pulsos)
void gravarPendentes(bool forcar = false)
{
    if (gravadoAte >= proxSeq)
        return;
    if (!forcar && passoAtual != passoDestino)
        return;

    bool novo = !LittleFS.exists(ARQUIVO_LOG);
    File f = LittleFS.open(ARQUIVO_LOG, "a");
    if (!f)
        return;
    if (novo)
        f.println(CABECALHO_LOG);

    while (gravadoAte < proxSeq)
    {
        uint32_t s = gravadoAte;
        if (proxSeq - s > MAX_EVENTOS)
            s = proxSeq - MAX_EVENTOS; // eventos antigos já sobrescritos na memória
        Evento e;
        portENTER_CRITICAL(&mux);
        e = hist[s % MAX_EVENTOS];
        portEXIT_CRITICAL(&mux);
        escreverEvento(f, e);
        gravadoAte = s + 1;
    }
    f.close();
}

void carregarHistorico()
{
    proxSeq = 0;
    primeiroSeq = 0;
    size_t tamanho = 0;
    bool formatoAntigo = false;

    File f = LittleFS.open(ARQUIVO_LOG, "r");
    if (f)
    {
        bool primeiro = true;
        String cab = f.readStringUntil('\n');
        cab.trim();
        formatoAntigo = (cab != CABECALHO_LOG);
        while (!formatoAntigo && f.available())
        {
            String l = f.readStringUntil('\n');
            l.trim();
            if (l.length() == 0 || !isDigit(l[0]))
                continue;
            unsigned long seq, ms;
            unsigned b, s;
            int v[NUM_SENS], d[NUM_SENS];
            long pa;
            float a, media, mediana, desvio;
            if (sscanf(l.c_str(), "%lu,%u,%lu,%u,%ld,%f,%d,%d,%d,%d,%d,%d,%d,%d,%f,%f,%f", &seq, &b, &ms, &s, &pa, &a,
                       &v[0], &v[1], &v[2], &v[3], &d[0], &d[1], &d[2], &d[3], &media, &mediana, &desvio) == 17 &&
                s >= 1 && s <= NUM_SENS)
            {
                Evento e;
                e.seq = seq;
                e.boot = b;
                e.ms = ms;
                e.sensor = s - 1;
                e.passo = pa;
                e.angulo = a;
                for (uint8_t i = 0; i < NUM_SENS; i++)
                {
                    e.v[i] = v[i];
                    e.d[i] = d[i];
                }
                e.media = media;
                e.mediana = mediana;
                e.desvio = desvio;
                hist[seq % MAX_EVENTOS] = e;
                if (primeiro)
                {
                    primeiroSeq = seq;
                    primeiro = false;
                }
                proxSeq = seq + 1;
            }
        }
        tamanho = f.size();
        f.close();
        if (formatoAntigo)
            LittleFS.remove(ARQUIVO_LOG); // arquivo de versão anterior (formato diferente)
    }
    gravadoAte = proxSeq;

    // Arquivo muito grande: reescreve só com os últimos eventos
    if (tamanho > TAMANHO_MAX_LOG && proxSeq > 0)
    {
        uint32_t ini = (proxSeq - primeiroSeq > MAX_EVENTOS) ? proxSeq - MAX_EVENTOS : primeiroSeq;
        LittleFS.remove(ARQUIVO_LOG);
        File w = LittleFS.open(ARQUIVO_LOG, "w");
        if (w)
        {
            w.println(CABECALHO_LOG);
            for (uint32_t s = ini; s < proxSeq; s++)
                escreverEvento(w, hist[s % MAX_EVENTOS]);
            w.close();
        }
        primeiroSeq = ini;
    }

    bootId = prefs.getUShort("boot", 0) + 1;
    prefs.putUShort("boot", bootId);
}

// ===================== ROTAS =====================
void handleRoot()
{
    File f = LittleFS.open("/index.html", "r");
    if (!f)
    {
        server.send(500, "text/plain",
                    "index.html nao encontrado. Execute: pio run -t uploadfs");
        return;
    }
    server.streamFile(f, "text/html");
    f.close();
}

void handleMove()
{
    if (!server.hasArg("dir") || !server.hasArg("inc"))
    {
        server.send(400, "text/plain", "Parametros invalidos");
        return;
    }
    // Incremento limitado a uma faixa segura (evita comparar float com igualdade)
    float inc = constrain(server.arg("inc").toFloat(), 0.01f, 90.0f);
    String dir = server.arg("dir");

    if (dir == "mais")
        definirAngulo(anguloDestino + inc);
    else if (dir == "menos")
        definirAngulo(anguloDestino - inc);
    else
    {
        server.send(400, "text/plain", "Direcao invalida");
        return;
    }

    server.send(200, "text/plain", "OK");
}

void handleAngle()
{
    if (!server.hasArg("value"))
    {
        server.send(400, "text/plain", "Angulo invalido");
        return;
    }
    definirAngulo(server.arg("value").toFloat());
    server.send(200, "text/plain", "OK");
}

void handleStop()
{
    parar();
    server.send(200, "text/plain", "OK");
}

void handleZero()
{
    if (movendo)
    {
        server.send(409, "text/plain", "Motor em movimento");
        return;
    }
    passoAtual = passoDestino = 0;
    anguloDestino = 0;
    server.send(200, "text/plain", "OK");
}

void handleDir()
{
    if (!server.hasArg("inv"))
    {
        server.send(400, "text/plain", "Parametro invalido");
        return;
    }
    if (passoAtual != passoDestino)
    {
        server.send(409, "text/plain", "Motor em movimento");
        return;
    }
    inverterDirecao = server.arg("inv") == "1";
    prefs.putBool("inv", inverterDirecao);
    server.send(200, "text/plain", "OK");
}

// Calibra o "repouso" dos sensores (grava na memória)
void handleCalibrar()
{
    if (passoAtual != passoDestino)
    {
        server.send(409, "text/plain", "Motor em movimento");
        return;
    }
    calibrarSensores();
    server.send(200, "text/plain", "OK");
}

void handleLimiar()
{
    if (!server.hasArg("value"))
    {
        server.send(400, "text/plain", "Parametro invalido");
        return;
    }
    int v = constrain(server.arg("value").toInt(), 10, 1500);
    limiar = v;
    prefs.putInt("lim", v);
    server.send(200, "text/plain", "OK");
}

void handleLimpar()
{
    LittleFS.remove(ARQUIVO_LOG);
    portENTER_CRITICAL(&mux);
    primeiroSeq = proxSeq;
    portEXIT_CRITICAL(&mux);
    gravadoAte = proxSeq;
    server.send(200, "text/plain", "OK");
}

void handleLogCsv()
{
    gravarPendentes(true);
    File f = LittleFS.open(ARQUIVO_LOG, "r");
    if (!f)
    {
        server.send(404, "text/plain", "Sem registros");
        return;
    }
    server.sendHeader("Content-Disposition", "attachment; filename=tombamentos.csv");
    server.streamFile(f, "text/csv");
    f.close();
}

// Lista (do mais novo para o mais antigo) os últimos eventos de tombamento
void handleEventos()
{
    uint32_t fim = proxSeq;
    uint32_t ini = (fim - primeiroSeq > MAX_EVENTOS) ? fim - MAX_EVENTOS : primeiroSeq;

    String r = "[";
    bool primeiro = true;
    for (uint32_t s = fim; s > ini; s--)
    {
        Evento e;
        portENTER_CRITICAL(&mux);
        e = hist[(s - 1) % MAX_EVENTOS];
        portEXIT_CRITICAL(&mux);

        if (!primeiro)
            r += ",";
        primeiro = false;
        r += "{\"seq\":" + String(e.seq);
        r += ",\"boot\":" + String(e.boot);
        r += ",\"ms\":" + String(e.ms);
        r += ",\"sensor\":" + String(e.sensor + 1);
        r += ",\"passo\":" + String(e.passo);
        r += ",\"angulo\":" + String(e.angulo, 2);
        r += ",\"v\":[";
        for (uint8_t i = 0; i < NUM_SENS; i++)
            r += (i ? "," : "") + String(e.v[i]);
        r += "],\"d\":[";
        for (uint8_t i = 0; i < NUM_SENS; i++)
            r += (i ? "," : "") + String(e.d[i]);
        r += "],\"media\":" + String(e.media, 1);
        r += ",\"mediana\":" + String(e.mediana, 1);
        r += ",\"desvio\":" + String(e.desvio, 1) + "}";
    }
    r += "]";
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", r);
}

void handleStatus()
{
    String r = "{\"angulo\":";
    r += String(passosParaGraus(passoAtual), 2);
    r += ",\"destino\":";
    r += String(anguloDestino, 2); // destino pedido
    r += ",\"micro\":";
    r += String(passoAtual);
    r += ",\"calculado\":";
    r += String(passosParaGraus(passoDestino), 2); // grau calculado pelos passos
    r += ",\"microDest\":";
    r += String(passoDestino);
    r += ",\"inv\":";
    r += inverterDirecao ? "true" : "false";
    r += ",\"movendo\":";
    r += (passoAtual != passoDestino) ? "true" : "false";

    // ---- sensores ----
    r += ",\"sens\":[";
    for (uint8_t i = 0; i < NUM_SENS; i++)
        r += (i ? "," : "") + String(sensVal[i]);
    r += "],\"base\":[";
    for (uint8_t i = 0; i < NUM_SENS; i++)
        r += (i ? "," : "") + String(sensBase[i]);
    r += "],\"tomb\":[";
    bool alguem = false;
    for (uint8_t i = 0; i < NUM_SENS; i++)
    {
        r += (i ? "," : "");
        r += sensTomb[i] ? "true" : "false";
        alguem |= sensTomb[i];
    }
    r += "],\"tombado\":";
    r += alguem ? "true" : "false";
    r += ",\"lim\":" + String(limiar);
    r += ",\"prox\":" + String(proxSeq);
    r += ",\"nEv\":" + String(proxSeq - primeiroSeq);
    r += ",\"boot\":" + String(bootId);
    r += ",\"up\":" + String(millis());
    r += "}";
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", r);
}

// ===================== CONFIGURAÇÕES (engrenagens, passos, aceleração) =====================
void carregarConfig()
{
    dentesPinhao = prefs.getInt("pin", DENTES_PINHAO_PADRAO);
    dentesCoroa = prefs.getInt("cor", DENTES_COROA_PADRAO);
    microPasso = prefs.getInt("mic", MICROPASSO_PADRAO);
    passosMotor = prefs.getInt("pm", PASSOS_MOTOR_PADRAO);
    periodoInicial = prefs.getInt("pini", PERIODO_INICIAL_PADRAO);
    periodoCruzeiro = prefs.getInt("pcru", PERIODO_CRUZEIRO_PADRAO);
    aceleracaoUs = prefs.getInt("ace", ACELERACAO_US_PADRAO);
    recalcularGeometria();
}

void handleCfg()
{
    String r = "{\"pinhao\":" + String(dentesPinhao);
    r += ",\"coroa\":" + String(dentesCoroa);
    r += ",\"micro\":" + String(microPasso);
    r += ",\"passos\":" + String(passosMotor);
    r += ",\"pini\":" + String(periodoInicial);
    r += ",\"pcru\":" + String(periodoCruzeiro);
    r += ",\"acel\":" + String(aceleracaoUs);
    r += ",\"gpp\":" + String(grausPorPasso, 5) + "}";
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", r);
}

void handleCfgSet()
{
    if (passoAtual != passoDestino)
    {
        server.send(409, "text/plain", "Motor em movimento");
        return;
    }
    const char *chaves[] = {"pinhao", "coroa", "micro", "passos", "pini", "pcru", "acel"};
    for (const char *k : chaves)
        if (!server.hasArg(k))
        {
            server.send(400, "text/plain", "Parametros invalidos");
            return;
        }

    int pin = server.arg("pinhao").toInt();
    int cor = server.arg("coroa").toInt();
    int mic = server.arg("micro").toInt();
    int pas = server.arg("passos").toInt();
    long pini = server.arg("pini").toInt();
    long pcru = server.arg("pcru").toInt();
    long ace = server.arg("acel").toInt();

    bool micOk = (mic == 1 || mic == 2 || mic == 4 || mic == 8 || mic == 16);
    if (pin < 1 || pin > 200 || cor < 1 || cor > 500 || !micOk || pas < 20 || pas > 1000 ||
        pini < 100 || pini > 20000 || pcru < 50 || pcru > pini || ace < 0 || ace > 200)
    {
        server.send(400, "text/plain", "Valores fora da faixa");
        return;
    }

    float ang = passosParaGraus(passoAtual); // preserva o ângulo atual da plataforma

    dentesPinhao = pin;
    dentesCoroa = cor;
    microPasso = mic;
    passosMotor = pas;
    periodoInicial = pini;
    periodoCruzeiro = pcru;
    aceleracaoUs = ace;
    recalcularGeometria();

    prefs.putInt("pin", pin);
    prefs.putInt("cor", cor);
    prefs.putInt("mic", mic);
    prefs.putInt("pm", pas);
    prefs.putInt("pini", pini);
    prefs.putInt("pcru", pcru);
    prefs.putInt("ace", ace);

    long p = grausParaPassos(ang);
    passoAtual = passoDestino = p;
    anguloDestino = passosParaGraus(p);
    server.send(200, "text/plain", "OK");
}

// ===================== SETUP / LOOP =====================
void setup()
{
    Serial.begin(115200);

    pinMode(STEP_PIN, OUTPUT);
    pinMode(DIR_PIN, OUTPUT);
    digitalWrite(STEP_PIN, LOW);
    digitalWrite(DIR_PIN, LOW);
#if EN_PIN >= 0
    pinMode(EN_PIN, OUTPUT);
#endif
    habilitarDriver(true);

    prefs.begin("tilt", false);
    inverterDirecao = prefs.getBool("inv", INVERTER_DIRECAO);
    limiar = prefs.getInt("lim", LIMIAR_PADRAO);
    carregarConfig();

    if (!LittleFS.begin(true))
        Serial.println("Falha ao montar LittleFS");

    // ---- sensores Hall ----
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db); // faixa ~0 a 3,1 V
    for (uint8_t i = 0; i < NUM_SENS; i++)
        pinMode(PINOS_SENS[i], INPUT);

    carregarHistorico();

    bool temBase = true;
    for (uint8_t i = 0; i < NUM_SENS; i++)
    {
        int b = prefs.getInt((String("b") + i).c_str(), -1);
        if (b < 0)
            temBase = false;
        else
            sensBase[i] = b;
    }
    delay(300); // deixa as leituras estabilizarem
    if (!temBase)
        calibrarSensores(); // primeira vez: usa a leitura atual como repouso

    xTaskCreatePinnedToCore(tarefaSensores, "sens", 4096, nullptr, 1, nullptr, 0);

    WiFi.mode(WIFI_AP);
    WiFi.softAP(ssid, password, 1, 0, 2); // canal 1, visível, máx. 2 clientes

    server.on("/", handleRoot);
    server.on("/move", handleMove);
    server.on("/angle", handleAngle);
    server.on("/stop", handleStop);
    server.on("/zero", handleZero);
    server.on("/dir", handleDir);
    server.on("/status", handleStatus);
    server.on("/eventos", handleEventos);
    server.on("/calibrar", handleCalibrar);
    server.on("/limiar", handleLimiar);
    server.on("/limpar", handleLimpar);
    server.on("/log.csv", handleLogCsv);
    server.on("/cfg", handleCfg);
    server.on("/cfgset", handleCfgSet);
    server.begin();

    Serial.printf("\nWi-Fi: %s | IP: %s\n", ssid, WiFi.softAPIP().toString().c_str());
    Serial.printf("Relacao %d:%d (%.2f:1) | Resolucao: %.4f graus/micropasso\n",
                  dentesCoroa, dentesPinhao, (float)dentesCoroa / dentesPinhao, grausPorPasso);
    Serial.printf("Sensores: limiar=%d | bases=%d,%d,%d,%d\n", (int)limiar,
                  (int)sensBase[0], (int)sensBase[1], (int)sensBase[2], (int)sensBase[3]);
}

void loop()
{
    server.handleClient();
    atualizarMotor();
    gravarPendentes();
}
