/*
  SMART CAR 4WD + 4 SENSOR + MENGHINDAR OTOMATIS 25 cm
  DASHBOARD WI-FI (LANDSCAPE) - ESP32 30 PIN
  KONSEP: TAHAN = JALAN, LEPAS = BERHENTI
  Wi-Fi: MOBIL-RC (sandi 12345678) -> buka http://192.168.4.1

  Indeks sensor: 0 = Depan-Kiri, 1 = Depan-Kanan, 2 = Belakang-Kiri, 3 = Belakang-Kanan

  - Mobil TIDAK bergerak sendiri saat menyala, hanya mengikuti tombol.
  - SENSOR ON : jarak <= 25 cm -> BERHENTI (direm) dulu, mundur sedikit, lalu putar menjauh
  - Walau tombol MAJU/MUNDUR ditahan terus, sensor tetap menghentikan mobil
  - Depan DAN belakang terhalang -> berhenti, lalu berputar mencari jalur bersih
  - SENSOR OFF: tanpa pengaman (untuk tes motor)
*/

#include <WiFi.h>
#include <WebServer.h>

WebServer server(80);

// ---------- Pin Driver L298N ----------
const int ENA = 25;
const int IN1 = 14;     // dipindah dari 26
const int IN2 = 27;
const int IN3 = 23;
const int IN4 = 22;
const int ENB = 32;

// ---------- Pin Sensor Ultrasonik ----------
const int TRIG[4] = {16, 17, 18, 21};
const int ECHO[4] = {34, 35, 36, 4};
const char* NAMA_SENSOR[4] = {"Depan-Kiri", "Depan-Kanan", "Belakang-Kiri", "Belakang-Kanan"};

#define LED_PIN 2

// ---------- Penyelarasan motor ----------
// Belok kanan/kiri kebalik? ubah TUKAR_SISI (true/false)
const bool TUKAR_SISI  = true;
const bool BALIK_KIRI  = false;
const bool BALIK_KANAN = false;
const float KOREKSI_KIRI  = 1.00;
const float KOREKSI_KANAN = 1.00;
const int RAMP_STEP = 20;

// ---------- PWM (LEDC) ----------
const int PWM_FREQ = 1000;
const int PWM_RES  = 8;

// ---------- Pengaturan ----------
const int JARAK_HINDAR    = 25;           // cm, jarak mulai menghindar
const int JARAK_BELOK     = 10;           // cm, belok manual diblokir kalau sisinya sedekat ini
const int JARAK_MIN_VALID = 2;
const unsigned long WAKTU_STOP_HINDAR = 400;   // ms, berhenti dulu sebelum menghindar
const unsigned long WAKTU_MUNDUR      = 350;   // ms, mundur/maju sedikit sebelum putar
const unsigned long WAKTU_PUTAR       = 600;   // ms, lama putar menjauh
const unsigned long WAKTU_BERHENTI    = 500;   // ms, berhenti dulu saat terjebak
const unsigned long WAKTU_CARI_MAKS   = 6000;  // ms, batas waktu cari jalur bersih
const int MARGIN_BERSIH = 5;                   // cm, jalur dianggap bersih kalau > JARAK_HINDAR + ini
const unsigned long WAKTU_REM = 150;           // ms, lama rem saat berhenti mendadak
const unsigned long SENSOR_INTERVAL = 15;      // ms, jeda antar pembacaan sensor
const unsigned long ECHO_TIMEOUT = 6000;       // us, batas tunggu pantulan (sekitar 1 meter)
const char* AP_SSID     = "MOBIL-RC";
const char* AP_PASSWORD = "12345678";
const float FAKTOR_BELOK = 0.30;
const unsigned long TIMEOUT_MS = 500;

// Urutan baca sensor: sensor di arah gerak dibaca lebih sering
const int POLA_DIAM[4]   = {0, 1, 2, 3};
const int POLA_MAJU[6]   = {0, 1, 0, 1, 2, 3};
const int POLA_MUNDUR[6] = {2, 3, 2, 3, 0, 1};
int idxPola = 0;

char drive = 'S';
char steer = 'C';
char tes   = '0';
int  speedVal = 200;
bool sensorOn = true;
int  tgtKiri = 0, tgtKanan = 0;
int  pwmKiri = 0, pwmKanan = 0;
bool sIN1 = false, sIN2 = false, sIN3 = false, sIN4 = false;
unsigned long lastCmd = 0, tSensor = 0, tCetak = 0, tRamp = 0;
long jarak[4]      = {999, 999, 999, 999};
long jarakLalu[4]  = {999, 999, 999, 999};
int  gagal[4] = {0, 0, 0, 0};
String blokInfo = "";
bool sedangRem = false;
unsigned long tRem = 0;

// ---------- Status menghindar ----------
// 0 = tidak, 1 = gerak menjauh sedikit, 2 = putar,
// 3 = terjebak: berhenti, 4 = terjebak: putar cari jalur bersih, 5 = menyerah,
// 6 = berhenti dulu sebelum menghindar
int  avState = 0;
unsigned long avT = 0;
char avDir = 'R';        // arah putar: L / R
int  avGerak = 0;        // -1 = mundur, +1 = maju

// ---------- PWM kompatibel core ESP32 v2.x dan v3.x ----------
void pwmSetup() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(ENA, PWM_FREQ, PWM_RES);
  ledcAttach(ENB, PWM_FREQ, PWM_RES);
#else
  ledcSetup(0, PWM_FREQ, PWM_RES);
  ledcSetup(1, PWM_FREQ, PWM_RES);
  ledcAttachPin(ENA, 0);
  ledcAttachPin(ENB, 1);
#endif
}

void pwmTulis(int pinEn, int nilai) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pinEn, nilai);
#else
  ledcWrite(pinEn == ENA ? 0 : 1, nilai);
#endif
}

// ---------- Baca jarak (cm) ----------
long bacaJarak(int i) {
  digitalWrite(TRIG[i], LOW);  delayMicroseconds(2);
  digitalWrite(TRIG[i], HIGH); delayMicroseconds(10);
  digitalWrite(TRIG[i], LOW);
  long durasi = pulseIn(ECHO[i], HIGH, ECHO_TIMEOUT);
  if (durasi == 0) return 999;
  return durasi * 0.034 / 2;
}

// Pakai bacaan TERBARU supaya respons cepat
long J(int i) {
  return jarak[i];
}

// ---------- Motor ----------
// kiri/kanan = sisi menurut arah mobil: -255..255 (negatif = mundur)
void setMotor(int kiri, int kanan) {
  pwmKiri = kiri;
  pwmKanan = kanan;

  // Tukar sisi kalau kabel kiri/kanan di L298N terbalik
  int kiriFis  = TUKAR_SISI ? kanan : kiri;
  int kananFis = TUKAR_SISI ? kiri  : kanan;

  int kiriArah  = BALIK_KIRI  ? -kiriFis  : kiriFis;
  int kananArah = BALIK_KANAN ? -kananFis : kananFis;

  sIN1 = kiriArah > 0;   sIN2 = kiriArah < 0;
  sIN3 = kananArah > 0;  sIN4 = kananArah < 0;
  digitalWrite(IN1, sIN1);  digitalWrite(IN2, sIN2);
  digitalWrite(IN3, sIN3);  digitalWrite(IN4, sIN4);

  pwmTulis(ENA, constrain((int)(abs(kiriFis)  * KOREKSI_KIRI),  0, 255));
  pwmTulis(ENB, constrain((int)(abs(kananFis) * KOREKSI_KANAN), 0, 255));

  digitalWrite(LED_PIN, (kiri != 0 || kanan != 0) ? HIGH : LOW);
}

// Rem: kedua pin arah HIGH dengan enable penuh
void aktifkanRem() {
  setMotor(0, 0);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, HIGH);
  pwmTulis(ENA, 255);
  pwmTulis(ENB, 255);
  sIN1 = sIN2 = sIN3 = sIN4 = true;
  sedangRem = true;
  tRem = millis();
}

int naikBertahap(int sekarang, int target) {
  if (target > sekarang) return min(sekarang + RAMP_STEP, target);
  if (target < sekarang) return max(sekarang - RAMP_STEP, target);
  return sekarang;
}

void updateMotor() {
  if (millis() - tRamp < 10) return;
  tRamp = millis();

  bool targetNol = (tgtKiri == 0 && tgtKanan == 0);

  // Sedang mengerem: tahan sampai waktu rem habis atau ada perintah jalan lagi
  if (sedangRem) {
    if (!targetNol || millis() - tRem >= WAKTU_REM) {
      sedangRem = false;
      setMotor(0, 0);                    // lepas rem
    } else {
      return;
    }
  }

  if (targetNol) {
    // Berhenti mendadak dari kondisi bergerak -> rem
    if (pwmKiri != 0 || pwmKanan != 0) aktifkanRem();
    return;
  }

  int nKiri  = naikBertahap(pwmKiri,  tgtKiri);
  int nKanan = naikBertahap(pwmKanan, tgtKanan);
  if (nKiri != pwmKiri || nKanan != pwmKanan) setMotor(nKiri, nKanan);
}

void hitungTarget() {
  // ---- MODE TES: satu sisi saja ----
  if (tes != '0') {
    avState = 0;
    int kiriT = 0, kananT = 0;
    if (tes == 'a') kiriT  =  speedVal;
    if (tes == 'b') kiriT  = -speedVal;
    if (tes == 'c') kananT =  speedVal;
    if (tes == 'd') kananT = -speedVal;
    blokInfo = "MODE TES: satu sisi saja, sensor tidak memblokir";
    tgtKiri  = kiriT;
    tgtKanan = kananT;
    return;
  }

  // Tombol dilepas atau sensor dimatikan -> batalkan semua manuver
  if (drive == 'S' || !sensorOn) avState = 0;

  bool depanKiri     = sensorOn && J(0) <= JARAK_HINDAR;
  bool depanKanan    = sensorOn && J(1) <= JARAK_HINDAR;
  bool belakangKiri  = sensorOn && J(2) <= JARAK_HINDAR;
  bool belakangKanan = sensorOn && J(3) <= JARAK_HINDAR;
  bool depan    = depanKiri || depanKanan;
  bool belakang = belakangKiri || belakangKanan;

  // Jalur dianggap bersih kalau sedikit lebih jauh dari batas (supaya tidak bolak-balik)
  bool depanBersih    = J(0) > JARAK_HINDAR + MARGIN_BERSIH && J(1) > JARAK_HINDAR + MARGIN_BERSIH;
  bool belakangBersih = J(2) > JARAK_HINDAR + MARGIN_BERSIH && J(3) > JARAK_HINDAR + MARGIN_BERSIH;

  blokInfo = sensorOn ? "" : "SENSOR MATI (mode tes): tidak ada pengaman";

  // ---- TERJEBAK: depan DAN belakang terhalang ----
  if (avState == 0 && sensorOn && (drive == 'F' || drive == 'B') && depan && belakang) {
    avState = 3;
    avT = millis();
  }

  // Tahap 3: berhenti dulu
  if (avState == 3) {
    if (millis() - avT >= WAKTU_BERHENTI) {
      avState = 4;
      avT = millis();
      // putar ke sisi yang lebih lega
      avDir = ((J(0) + J(2)) >= (J(1) + J(3))) ? 'L' : 'R';
    } else {
      tgtKiri = 0; tgtKanan = 0;
      blokInfo = "TERJEBAK: berhenti, depan dan belakang terhalang";
      return;
    }
  }

  // Tahap 4: putar di tempat sampai arah yang ditekan bersih
  if (avState == 4) {
    bool bersih = (drive == 'F') ? depanBersih : belakangBersih;
    if (bersih) {
      avState = 0;                       // jalur ketemu, lanjut manual
    } else if (millis() - avT >= WAKTU_CARI_MAKS) {
      avState = 5;                       // menyerah
    } else {
      if (avDir == 'L') { tgtKiri = -speedVal; tgtKanan =  speedVal; }
      else              { tgtKiri =  speedVal; tgtKanan = -speedVal; }
      blokInfo = "MENCARI JALUR BERSIH: berputar";
      return;
    }
  }

  // Tahap 5: tidak ada jalur bersih, diam sampai tombol dilepas
  if (avState == 5) {
    tgtKiri = 0; tgtKanan = 0;
    blokInfo = "TIDAK ADA JALUR BERSIH: lepas tombol lalu coba lagi";
    return;
  }

  // ---- Mulai menghindar biasa (hanya satu arah yang terhalang) ----
  if (avState == 0 && sensorOn) {
    if (drive == 'F' && depan) {
      avDir = (J(0) < J(1)) ? 'R' : (J(1) < J(0)) ? 'L' : 'R';
      avGerak = -1;
      avState = 6;                       // berhenti dulu
      avT = millis();
    } else if (drive == 'B' && belakang) {
      avDir = (J(2) < J(3)) ? 'L' : (J(3) < J(2)) ? 'R' : 'R';
      avGerak = 1;
      avState = 6;                       // berhenti dulu
      avT = millis();
    }
  }

  // ---- Tahap 6: berhenti dulu sebelum menghindar ----
  if (avState == 6) {
    if (millis() - avT >= WAKTU_STOP_HINDAR) {
      avState = 1;
      avT = millis();
    } else {
      tgtKiri = 0; tgtKanan = 0;
      blokInfo = "RINTANGAN: berhenti dulu";
      return;
    }
  }

  // ---- Tahap 1: gerak menjauh sedikit ----
  if (avState == 1) {
    bool selesai = (millis() - avT >= WAKTU_MUNDUR) ||
                   (avGerak < 0 && belakang) || (avGerak > 0 && depan);
    if (selesai) {
      avState = 2;
      avT = millis();
    } else {
      tgtKiri  = avGerak * speedVal;
      tgtKanan = avGerak * speedVal;
      blokInfo = "MENGHINDAR: menjauh sedikit";
      return;
    }
  }

  // ---- Tahap 2: putar menjauh ----
  if (avState == 2) {
    if (millis() - avT >= WAKTU_PUTAR) {
      avState = 0;
    } else {
      if (avDir == 'L') { tgtKiri = -speedVal; tgtKanan =  speedVal; }
      else              { tgtKiri =  speedVal; tgtKanan = -speedVal; }
      blokInfo = (avDir == 'L') ? "MENGHINDAR: putar ke kiri" : "MENGHINDAR: putar ke kanan";
      return;
    }
  }

  // ---- Kendali manual ----
  char steerEf = steer;
  bool kiriBlok  = sensorOn && (J(0) <= JARAK_BELOK || J(2) <= JARAK_BELOK);
  bool kananBlok = sensorOn && (J(1) <= JARAK_BELOK || J(3) <= JARAK_BELOK);
  if (steerEf == 'L' && kiriBlok)  { steerEf = 'C'; blokInfo = "Belok kiri diblokir: rintangan di sisi kiri"; }
  if (steerEf == 'R' && kananBlok) { steerEf = 'C'; blokInfo = "Belok kanan diblokir: rintangan di sisi kanan"; }

  int kiri = 0, kanan = 0;
  if (drive == 'F') { kiri = speedVal;  kanan = speedVal; }
  if (drive == 'B') { kiri = -speedVal; kanan = -speedVal; }

  if (drive == 'S') {
    if (steerEf == 'L') { kiri = -speedVal; kanan = speedVal; }
    if (steerEf == 'R') { kiri = speedVal;  kanan = -speedVal; }
  } else {
    if (steerEf == 'L') kiri  = (int)(kiri  * FAKTOR_BELOK);
    if (steerEf == 'R') kanan = (int)(kanan * FAKTOR_BELOK);
  }

  tgtKiri  = kiri;
  tgtKanan = kanan;
}

const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no, viewport-fit=cover">
<title>Dashboard Mobil RC</title>
<style>
  * { box-sizing: border-box; -webkit-tap-highlight-color: transparent; user-select: none;
      -webkit-user-select: none; -webkit-touch-callout: none; touch-action: manipulation; }
  html, body { margin:0; height:100%; }
  body { font-family:sans-serif; background:#12151c; color:#fff; text-align:center;
         padding:8px 12px; overflow:hidden; }

  .top { display:flex; align-items:center; gap:8px; height:50px; }
  h1 { font-size:15px; margin:0 6px 0 0; white-space:nowrap; }
  .status { display:flex; gap:6px; flex:1; justify-content:center; }
  .card { background:#1e2330; border-radius:8px; padding:4px 10px; font-size:10px; min-width:70px; }
  .card b { display:block; font-size:14px; margin-top:1px; }
  #dot { display:inline-block; width:8px; height:8px; border-radius:50%; background:#d93a3a; margin-right:5px; }
  #dot.ok { background:#3ad96a; }
  .fsbtn { background:#2a3042; color:#fff; border:none; border-radius:8px; padding:8px 12px; font-size:13px; }

  .main { display:grid; grid-template-columns:1fr 1.15fr 1fr; gap:10px;
          height:calc(100vh - 66px); align-items:center; }
  .padL { display:grid; grid-template-columns:1fr 1fr; gap:10px; }
  .padR { display:grid; grid-template-rows:1fr 1fr; gap:10px; height:100%; max-height:300px; }

  .btn { border:none; border-radius:16px; color:#fff; font-size:15px; font-weight:bold;
         background:#2d6cdf; touch-action:none; min-height:70px; }
  .padL .btn { height:min(46vh, 170px); }
  .padR .btn { height:100%; font-size:18px; }
  .belok { background:#d98a1f; }
  .btn.on { filter:brightness(1.5); transform:scale(.96); outline:3px solid #fff; }

  .sensor { display:grid; grid-template-columns:1fr 1fr; gap:6px; margin-bottom:6px; }
  .sc { background:#1e2330; border-radius:8px; padding:5px; font-size:10px; }
  .sc b { display:block; font-size:14px; margin-top:1px; }
  .sc.bahaya { background:#7a1f1f; }
  #blok { min-height:16px; color:#ff6b6b; font-size:12px; font-weight:bold; margin-bottom:4px; }

  .roda { display:flex; gap:8px; justify-content:center; margin-bottom:4px; }
  .roda > div { flex:1; font-size:10px; }
  .bar { height:8px; background:#1e2330; border-radius:5px; margin-top:3px; position:relative; overflow:hidden; }
  .bar i { position:absolute; top:0; height:100%; }
  #pin { font-size:10px; color:#8a97ad; margin-bottom:4px; }

  .tesgrid { display:grid; grid-template-columns:1fr 1fr; gap:5px; margin:5px 0; }
  .btn.tes { background:#6b3fa0; font-size:10px; min-height:34px; border-radius:8px; }

  .slider { width:95%; touch-action:auto; }
  .lbl { font-size:11px; }
  .hint { font-size:10px; color:#8a97ad; margin-top:4px; }
  #rotasi { display:none; background:#d98a1f; color:#12151c; font-weight:bold;
            border-radius:8px; padding:6px; font-size:12px; margin:4px 0 8px; }

  @media (orientation: portrait) {
    body { overflow:auto; height:auto; }
    #rotasi { display:block; }
    .top { flex-wrap:wrap; height:auto; justify-content:center; }
    .status { flex-wrap:wrap; }
    .main { grid-template-columns:1fr; height:auto; }
    .padR { grid-template-rows:auto; max-height:none; }
    .padL .btn { height:84px; }
    .padR .btn { height:84px; }
  }
</style>
</head>
<body>
  <div class="top">
    <h1>Mobil RC</h1>
    <div class="status">
      <div class="card">Koneksi<b><span id="dot"></span><span id="kon">...</span></b></div>
      <div class="card">Arah<b id="arah">STOP</b></div>
      <div class="card">Belok<b id="bel">LURUS</b></div>
      <div class="card">Kecepatan<b id="kec">78%</b></div>
    </div>
    <button class="fsbtn" id="sn">SENSOR ON</button>
    <button class="fsbtn" id="fs">&#9974; Penuh</button>
  </div>
  <div id="rotasi">Putar HP ke mode landscape (mendatar) untuk tampilan remote</div>

  <div class="main">
    <div class="padL">
      <button class="btn belok" data-k="L">&#9664; KIRI</button>
      <button class="btn belok" data-k="R">KANAN &#9654;</button>
    </div>

    <div>
      <div class="sensor">
        <div class="sc" id="s0">Depan-Kiri<b id="j0">-</b></div>
        <div class="sc" id="s1">Depan-Kanan<b id="j1">-</b></div>
        <div class="sc" id="s2">Belakang-Kiri<b id="j2">-</b></div>
        <div class="sc" id="s3">Belakang-Kanan<b id="j3">-</b></div>
      </div>
      <div id="blok"></div>
      <div class="roda">
        <div>Roda kiri <span id="pl">0</span><div class="bar"><i id="bl"></i></div></div>
        <div>Roda kanan <span id="pr">0</span><div class="bar"><i id="br"></i></div></div>
      </div>
      <div id="pin">IN1 - IN2 - IN3 - IN4 -</div>
      <div class="lbl">Kecepatan</div>
      <input id="sp" class="slider" type="range" min="0" max="255" value="200">
      <div class="tesgrid">
        <button class="btn tes" data-x="a">TES KIRI MAJU</button>
        <button class="btn tes" data-x="c">TES KANAN MAJU</button>
        <button class="btn tes" data-x="b">TES KIRI MUNDUR</button>
        <button class="btn tes" data-x="d">TES KANAN MUNDUR</button>
      </div>
      <div class="hint">Tahan tombol = jalan, lepas = berhenti. Sensor ON: berhenti dulu lalu menghindar di 25 cm.</div>
    </div>

    <div class="padR">
      <button class="btn" data-k="F">&#9650; MAJU</button>
      <button class="btn" data-k="B">&#9660; MUNDUR</button>
    </div>
  </div>

<script>
  let drive = 'S', steer = 'C', tes = '0', spd = 200, sens = true;
  const nama  = {F:'MAJU', B:'MUNDUR', S:'STOP'};
  const namaT = {L:'KIRI', R:'KANAN', C:'LURUS'};

  function kirim() {
    fetch('/cmd?d=' + drive + '&t=' + steer + '&s=' + spd + '&a=' + (sens ? 1 : 0) + '&x=' + tes).catch(() => {});
    document.getElementById('arah').textContent = tes !== '0' ? 'TES' : nama[drive];
    document.getElementById('bel').textContent  = namaT[steer];
  }

  document.querySelectorAll('.btn').forEach(b => {
    const k = b.dataset.k, x = b.dataset.x;
    b.addEventListener('pointerdown', e => {
      e.preventDefault();
      b.setPointerCapture(e.pointerId);
      b.classList.add('on');
      if (x) tes = x;
      else if (k === 'F' || k === 'B') drive = k;
      else steer = k;
      kirim();
    });
    ['pointerup', 'pointercancel', 'lostpointercapture'].forEach(ev =>
      b.addEventListener(ev, () => {
        if (!b.classList.contains('on')) return;
        b.classList.remove('on');
        if (x) { if (tes === x) tes = '0'; }
        else if (k === 'F' || k === 'B') { if (drive === k) drive = 'S'; }
        else { if (steer === k) steer = 'C'; }
        kirim();
      }));
    b.addEventListener('contextmenu', e => e.preventDefault());
  });

  const peta = {w:'F', arrowup:'F', s:'B', arrowdown:'B', a:'L', arrowleft:'L', d:'R', arrowright:'R'};
  document.addEventListener('keydown', e => {
    const k = peta[e.key.toLowerCase()]; if (!k || e.repeat) return;
    if (k === 'F' || k === 'B') drive = k; else steer = k;
    kirim();
  });
  document.addEventListener('keyup', e => {
    const k = peta[e.key.toLowerCase()]; if (!k) return;
    if (k === 'F' || k === 'B') { if (drive === k) drive = 'S'; }
    else { if (steer === k) steer = 'C'; }
    kirim();
  });

  function stopSemua() { drive = 'S'; steer = 'C'; tes = '0'; kirim(); }
  window.addEventListener('blur', stopSemua);
  window.addEventListener('orientationchange', stopSemua);

  document.getElementById('sp').addEventListener('input', e => {
    spd = parseInt(e.target.value);
    document.getElementById('kec').textContent = Math.round(spd / 255 * 100) + '%';
    kirim();
  });
  document.getElementById('kec').textContent = Math.round(spd / 255 * 100) + '%';

  document.getElementById('sn').addEventListener('click', () => {
    sens = !sens;
    const b = document.getElementById('sn');
    b.textContent = sens ? 'SENSOR ON' : 'SENSOR OFF';
    b.style.background = sens ? '#2a3042' : '#a32020';
    kirim();
  });

  document.getElementById('fs').addEventListener('click', async () => {
    try {
      await document.documentElement.requestFullscreen();
      if (screen.orientation && screen.orientation.lock) await screen.orientation.lock('landscape');
    } catch (e) {}
  });

  setInterval(kirim, 150);

  function bar(id, nilai) {
    const el = document.getElementById(id);
    const p = Math.abs(nilai) / 255 * 50;
    el.style.width = p + '%';
    el.style.left = nilai >= 0 ? '50%' : (50 - p) + '%';
    el.style.background = nilai >= 0 ? '#3ad96a' : '#ff6b6b';
  }
  setInterval(() => {
    fetch('/status').then(r => r.json()).then(j => {
      document.getElementById('dot').className = 'ok';
      document.getElementById('kon').textContent = 'Terhubung';
      document.getElementById('pl').textContent = j.l;
      document.getElementById('pr').textContent = j.r;
      bar('bl', j.l); bar('br', j.r);
      document.getElementById('pin').textContent =
        'IN1 ' + j.p[0] + '  IN2 ' + j.p[1] + '  IN3 ' + j.p[2] + '  IN4 ' + j.p[3];
      for (let i = 0; i < 4; i++) {
        const v = j.j[i];
        document.getElementById('j' + i).textContent = v >= 400 ? '> 400 cm' : v + ' cm';
        document.getElementById('s' + i).className = 'sc' + (v <= 25 ? ' bahaya' : '');
      }
      document.getElementById('blok').textContent = j.b;
    }).catch(() => {
      document.getElementById('dot').className = '';
      document.getElementById('kon').textContent = 'Putus';
    });
  }, 400);
  kirim();
</script>
</body>
</html>
)rawliteral";

void handleRoot() {
  server.send_P(200, "text/html", PAGE);
}

void handleCmd() {
  if (server.hasArg("s")) speedVal = constrain(server.arg("s").toInt(), 0, 255);
  if (server.hasArg("a")) sensorOn = (server.arg("a") == "1");
  if (server.hasArg("d")) {
    String d = server.arg("d");
    if (d.length() > 0 && (d[0] == 'F' || d[0] == 'B' || d[0] == 'S')) drive = d[0];
  }
  if (server.hasArg("t")) {
    String t = server.arg("t");
    if (t.length() > 0 && (t[0] == 'L' || t[0] == 'R' || t[0] == 'C')) steer = t[0];
  }
  if (server.hasArg("x")) {
    String x = server.arg("x");
    if (x.length() > 0 && (x[0] == '0' || x[0] == 'a' || x[0] == 'b' || x[0] == 'c' || x[0] == 'd')) tes = x[0];
  }
  lastCmd = millis();
  hitungTarget();
  server.send(200, "text/plain", "OK");
}

void handleStatus() {
  String p = String(sIN1 ? 1 : 0) + String(sIN2 ? 1 : 0) + String(sIN3 ? 1 : 0) + String(sIN4 ? 1 : 0);
  String j = "{\"l\":" + String(pwmKiri) + ",\"r\":" + String(pwmKanan) + ",\"p\":\"" + p + "\",\"j\":[";
  for (int i = 0; i < 4; i++) { j += String(jarak[i]); if (i < 3) j += ","; }
  j += "],\"b\":\"" + blokInfo + "\"}";
  server.send(200, "application/json", j);
}

void setup() {
  // ---- PERTAMA: pastikan semua pin motor mati sebelum hal lain ----
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  digitalWrite(ENA, LOW); digitalWrite(ENB, LOW);

  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  pwmSetup();
  for (int i = 0; i < 4; i++) {
    pinMode(TRIG[i], OUTPUT);
    digitalWrite(TRIG[i], LOW);
    pinMode(ECHO[i], INPUT);
  }
  setMotor(0, 0);

  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  WiFi.softAP(AP_SSID, AP_PASSWORD, 1, 0, 2);

  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/status", handleStatus);
  server.begin();

  Serial.println("\n=== MOBIL SIAP (diam sampai ada perintah) ===");
  Serial.println("'---' = tidak ada echo, '!' = jarak <= 25 cm\n");
}

void loop() {
  server.handleClient();
  updateMotor();

  if (millis() - tSensor >= SENSOR_INTERVAL) {
    tSensor = millis();

    // Pilih sensor: yang searah gerakan dibaca lebih sering
    int panjang = (drive == 'F' || drive == 'B') ? 6 : 4;
    if (idxPola >= panjang) idxPola = 0;
    int s;
    if (drive == 'F')      s = POLA_MAJU[idxPola];
    else if (drive == 'B') s = POLA_MUNDUR[idxPola];
    else                   s = POLA_DIAM[idxPola];
    idxPola++;

    long d = bacaJarak(s);

    // Bacaan di bawah JARAK_MIN_VALID dianggap noise dan diabaikan
    if (d == 999 || d >= JARAK_MIN_VALID) {
      jarakLalu[s] = jarak[s];
      jarak[s] = d;
      if (d == 999) gagal[s]++; else gagal[s] = 0;
    }

    if (gagal[s] == 40) {
      Serial.print(">> Sensor "); Serial.print(NAMA_SENSOR[s]);
      Serial.println(" tidak ada echo berkali-kali. Cek VCC, GND, kabel TRIG/ECHO (atau memang tidak ada benda di depannya).");
    }

    hitungTarget();
  }

  if (millis() - tCetak >= 300) {
    tCetak = millis();
    for (int i = 0; i < 4; i++) {
      Serial.print(NAMA_SENSOR[i]); Serial.print(": ");
      if (jarak[i] >= 999) Serial.print("---   ");
      else {
        Serial.print(jarak[i]); Serial.print(" cm");
        if (jarak[i] <= JARAK_HINDAR) Serial.print(" !");
        Serial.print("  ");
      }
      if (i < 3) Serial.print("| ");
    }
    Serial.println();
  }

  // FAILSAFE: tidak ada kontak dari HP > 0,5 detik -> STOP
  if ((drive != 'S' || steer != 'C' || tes != '0' || avState != 0) && millis() - lastCmd > TIMEOUT_MS) {
    drive = 'S';
    steer = 'C';
    tes   = '0';
    avState = 0;
    sensorOn = true;
    hitungTarget();
  }
}