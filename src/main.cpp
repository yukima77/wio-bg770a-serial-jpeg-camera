#include <Adafruit_TinyUSB.h>
#include <csignal>
#include <ctime>
#include <WioCellular.h>
#include <ArduinoHttpClient.h>

// ===== UART (camera) =====
#define CAM Serial1

// ===== セルラー設定 =====
#define SEARCH_ACCESS_TECHNOLOGY (WioCellularNetwork::SearchAccessTechnology::LTEM)
#define LTEM_BAND (WioCellularNetwork::ALL_LTEM_BAND)
static const char APN[] = "soracom.io";

// ===== SORACOM Harvest Files 設定 =====
// SORACOM Air SIM 経由なら API キー不要・SIM 認証で書き込まれる
static const char HOST[] = "harvest-files.soracom.io";
static const char PATH_DIR[] = "/wio-camera/";
static constexpr int PORT = 80;

// ===== タイミング =====
static constexpr uint32_t INTERVAL = 1000 * 60 * 30;         // 30 分
static constexpr uint32_t POWER_ON_TIMEOUT = 1000 * 20;
static constexpr uint32_t NETWORK_TIMEOUT = 1000 * 60 * 3;
static constexpr uint32_t RECEIVE_TIMEOUT = 1000 * 30;
static constexpr uint32_t POWER_OFF_DELAY_TIME = 1000 * 3;

// ===== JPEG バッファ =====
// 640x480 の JPEG は条件次第で 50KB を超えるため余裕を持って 80KB
// グローバル静的確保のため、未使用時も常時 80KB を占有する
static constexpr int MAX_JPEG = 80000;
static uint8_t g_jpegBuf[MAX_JPEG];
static int g_jpegSize = 0;

// ===== コマンド送信 =====
static void sendCommand(const uint8_t *cmd, size_t len)
{
  CAM.write(cmd, len);
}

// ===== データ読込み =====
static int readBytes(uint8_t *buf, int len, int timeout = 2000)
{
  int i = 0;
  unsigned long start = millis();

  while (i < len && (millis() - start < timeout))
  {
    if (CAM.available())
    {
      buf[i++] = CAM.read();
    }
  }
  return i;
}

// ===== UART受信バッファ排出（quiet_ms 無音まで読み捨て）=====
static void drainSerial(unsigned long quiet_ms = 200)
{
  unsigned long last = millis();
  while (millis() - last < quiet_ms)
  {
    if (CAM.available())
    {
      CAM.read();
      last = millis();
    }
  }
}

// ===== JPEG読み出し（分割）→ g_jpegBuf に格納 =====
static bool readJPEG(int total_size)
{
  if (total_size > MAX_JPEG)
  {
    Serial.printf("JPEG too large: %d > %d\n", total_size, MAX_JPEG);
    return false;
  }

  const int chunk = 256;
  uint8_t tmp[chunk + 10];
  int addr = 0;

  while (addr < total_size)
  {
    int read_len = min(chunk, total_size - addr);

    uint8_t cmd[] = {
        0x56, 0x00, 0x32, 0x0C,
        0x00, 0x0A,
        (uint8_t)(addr >> 24),
        (uint8_t)(addr >> 16),
        (uint8_t)(addr >> 8),
        (uint8_t)(addr & 0xFF),
        (uint8_t)(read_len >> 24),
        (uint8_t)(read_len >> 16),
        (uint8_t)(read_len >> 8),
        (uint8_t)(read_len & 0xFF),
        0x00, 0x0A};

    sendCommand(cmd, sizeof(cmd));
    delay(10);

    // 応答 = 5B プレフィックス + read_len データ + 5B サフィックス
    int recv = readBytes(tmp, read_len + 10, 2000);
    if (recv < read_len + 10)
    {
      Serial.printf("Read error at addr=%d: got %d expected %d\n", addr, recv, read_len + 10);
      return false;
    }

    memcpy(g_jpegBuf + addr, tmp + 5, read_len);
    addr += read_len;
  }

  g_jpegSize = total_size;
  return true;
}

// ===== 撮影処理 =====
static bool captureJPEG()
{
  Serial.println("=== Capture Start ===");

  // ローカル UART をデフォルト 38400 に戻す（前回 115200 で終わっている）
  CAM.end();
  CAM.begin(38400);
  delay(50);
  drainSerial(50);

  // ① 解像度を 640x480 に設定（SCCB レジスタ 0x19 へ書き込み）
  //    値: 0x00=640x480, 0x11=320x240, 0x22=160x120
  uint8_t framesize_cmd[] = {0x56, 0x00, 0x31, 0x05, 0x04, 0x01, 0x00, 0x19, 0x00};
  sendCommand(framesize_cmd, sizeof(framesize_cmd));
  uint8_t fs_resp[5];
  readBytes(fs_resp, 5, 500);
  drainSerial(50);

  // ② リセット → 解像度設定を反映。起動バナーが約2-3秒間流れるので排出する
  uint8_t reset_cmd[] = {0x56, 0x00, 0x26, 0x00};
  sendCommand(reset_cmd, sizeof(reset_cmd));
  delay(3000);
  drainSerial(300);

  // ③ ボーレートを 115200 に昇圧（VC0706 の SET_PORT_BAUD）
  //    115200 = 0x0DA6 (リセットでデフォルト 38400 に戻るので毎回設定が必要)
  uint8_t baud_cmd[] = {0x56, 0x00, 0x24, 0x03, 0x01, 0x0D, 0xA6};
  sendCommand(baud_cmd, sizeof(baud_cmd));
  uint8_t b_resp[5];
  readBytes(b_resp, 5, 500);
  delay(50);
  CAM.end();
  CAM.begin(115200);
  delay(50);
  drainSerial(50);

  // ④ 撮影（フレーム停止）
  uint8_t stop_cmd[] = {0x56, 0x00, 0x36, 0x01, 0x00};
  sendCommand(stop_cmd, sizeof(stop_cmd));
  delay(200);
  drainSerial(50);

  // ⑤ サイズ取得
  uint8_t size_cmd[] = {0x56, 0x00, 0x34, 0x01, 0x00};
  sendCommand(size_cmd, sizeof(size_cmd));

  uint8_t resp[9];
  if (readBytes(resp, 9) != 9)
  {
    Serial.println("Size read error");
    return false;
  }

  // GET_FBUF_LEN 応答: 76 00 34 00 04 <size 4B BE>
  int size = ((uint32_t)resp[5] << 24) | ((uint32_t)resp[6] << 16) |
             ((uint32_t)resp[7] << 8) | resp[8];

  Serial.printf("JPEG size: %d\n", size);

  if (size <= 0 || size > MAX_JPEG)
  {
    Serial.println("Invalid size");
    return false;
  }

  // ⑥ JPEG 取得
  if (!readJPEG(size)) return false;

  // SOI/EOI 妥当性確認
  if (g_jpegBuf[0] != 0xFF || g_jpegBuf[1] != 0xD8)
  {
    Serial.printf("Invalid SOI: %02X %02X\n", g_jpegBuf[0], g_jpegBuf[1]);
    return false;
  }

  Serial.printf("Captured %d bytes (SOI=%02X%02X EOI=%02X%02X)\n",
                g_jpegSize,
                g_jpegBuf[0], g_jpegBuf[1],
                g_jpegBuf[g_jpegSize - 2], g_jpegBuf[g_jpegSize - 1]);

  return true;
}

// ===== ファイルパス生成: /wio-camera/img-YYYYMMDD-HHMMSS.jpg (JST) =====
// 時刻取得失敗時は millis ベースのフォールバック名にする
static void buildPutPath(char *out, size_t outSize)
{
  time_t t;
  int diff = 0;
  if (WioCellular.getClock(&t, &diff) == WioCellularResult::Ok)
  {
    // 観測上 BG770A の AT+CCLK? は UTC を返すため +9h で JST に変換する
    time_t jst = t + 9 * 3600;
    struct tm *tm = gmtime(&jst);
    char ts[24];
    if (tm && strftime(ts, sizeof(ts), "%Y%m%d-%H%M%S", tm) > 0)
    {
      Serial.printf("Clock: t=%ld diff=%d -> JST %s\n", (long)t, diff, ts);
      snprintf(out, outSize, "%simg-%s.jpg", PATH_DIR, ts);
      return;
    }
  }
  snprintf(out, outSize, "%simg-boot%lu.jpg", PATH_DIR, (unsigned long)millis());
}

// ===== Harvest Files へ HTTP PUT =====
static bool uploadToHarvest()
{
  char path[64];
  buildPutPath(path, sizeof(path));

  Serial.printf("### PUT http://%s%s (%d bytes)\n", HOST, path, g_jpegSize);

  int statusCode = -1;
  String responseBody;
  {
    WioCellularArduinoTcpClient<WioCellularModule> client{WioCellular, WioNetwork.config.pdpContextId};
    HttpClient httpClient{client, HOST, PORT};
    httpClient.setTimeout(RECEIVE_TIMEOUT);

    int r = httpClient.put(path, "image/jpeg", g_jpegSize, g_jpegBuf);
    if (r != 0)
    {
      Serial.printf("ERROR: Failed to HTTP PUT %d\n", r);
      return false;
    }

    statusCode = httpClient.responseStatusCode();
    responseBody = httpClient.responseBody();
  }

  Serial.printf("Status: %d  Body: %s\n", statusCode, responseBody.c_str());
  return statusCode >= 200 && statusCode < 300;
}

// ===== abort ハンドラ =====
static void abortHandler(int sig)
{
  Serial.printf("ABORT: Signal %d received\n", sig);
  yield();

  vTaskSuspendAll();
  while (true)
  {
    ledOn(LED_BUILTIN);
    nrfx_coredep_delay_us(100000);
    ledOff(LED_BUILTIN);
    nrfx_coredep_delay_us(100000);
  }
}

// ===== セットアップ =====
void setup()
{
  signal(SIGABRT, abortHandler);

  Serial.begin(115200);
  {
    auto start = millis();
    while (!Serial && millis() - start < 5000) delay(2);
  }
  Serial.println();
  Serial.println("==== Wio BG770A Camera -> SORACOM Harvest Files ====");

  // Grove 電源は撮影時のみ ON にする（初期は OFF）
  pinMode(PIN_VGROVE_ENABLE, OUTPUT);
  digitalWrite(PIN_VGROVE_ENABLE, VGROVE_ENABLE_OFF);

  CAM.begin(38400);

  // セルラー設定（実際の powerOn / network begin は loop() で都度行う）
  WioNetwork.config.searchAccessTechnology = SEARCH_ACCESS_TECHNOLOGY;
  WioNetwork.config.ltemBand = LTEM_BAND;
  WioNetwork.config.apn = APN;

  WioCellular.begin();
}

// ===== ループ =====
void loop()
{
  digitalWrite(LED_BUILTIN, HIGH);

  // ① カメラ電源 ON → 起動待ち → 撮影
  digitalWrite(PIN_VGROVE_ENABLE, VGROVE_ENABLE_ON);
  delay(2000);

  bool captured = captureJPEG();

  // ② カメラ電源 OFF（撮影が終わったらすぐ落とす）
  digitalWrite(PIN_VGROVE_ENABLE, VGROVE_ENABLE_OFF);

  // ③ セルラーモジュール電源 ON → 網登録
  if (captured)
  {
    if (WioCellular.powerOn(POWER_ON_TIMEOUT) != WioCellularResult::Ok)
    {
      Serial.println("Cellular power on failed");
    }
    else
    {
      WioNetwork.begin();

      if (WioNetwork.waitUntilCommunicationAvailable(NETWORK_TIMEOUT))
      {
        uploadToHarvest();
      }
      else
      {
        Serial.println("Network not available");
      }

      // ④ セルラーモジュール電源 OFF（NET/STATUS LED もこれで消える）
      WioCellular.doWorkUntil(POWER_OFF_DELAY_TIME);
      WioNetwork.end();
      WioCellular.powerOff();
    }
  }

  digitalWrite(LED_BUILTIN, LOW);

  // ⑤ 次サイクルまで待機
  WioCellular.doWorkUntil(INTERVAL);
}
