// WiFi library i login na mrezu
#include <WiFiNINA.h>
#include "arduino_secrets.h";
// Gps library, od soldereda library nije podrzan jer je u njemu softwareSerial koji nije podrzan sa arduinom WiFi 1010
#include <TinyGPS.h>
TinyGPS gps;
// RTC library
#include <RTCZero.h>

//RFID library
#include <SPI.h>
#include <MFRC522.h>

// LCD 128x64
#include "ST7920_GFX_Library.h"
#include "Adafruit_GFX.h"
#define CS_PIN 3 //CS (RS) LCD pin
ST7920 display(CS_PIN); //LCD library

// rfid
#define SS_PIN 7 // SDA pin
#define RST_PIN 6 // Reset pin
MFRC522 mfrc522(SS_PIN, RST_PIN);   // Stvori MFRC522 instance

RTCZero rtc;
unsigned long epoch;

// broj pokusaja do NTP servicea
int brojPokusaja = 0, maxPokusaji = 6;
const int CET = 2;
byte godina = 0; // moze samo biti zadnja 2 broja godine
byte mjesec = 0;
byte dan = 0;
byte sat = 0;
byte minuta = 0;
byte sekunda = 0;

char ssid[] = SECRET_SSID;        // network SSID
char pass[] = SECRET_PASS;        // network lozinka
int keyIndex = 0;                 // network key Index broj (potrebno samo za WEP)
int status = WL_IDLE_STATUS;      // connection status
WiFiServer server(80);            // server socket

WiFiClient client = server.available();

// gps
static void pametanDelay(unsigned long ms);
static void print_float(float val, float invalid, int len, int prec);
static void print_float_web(float val, float invalid, int len, int prec);
float lat, lon, latitude, longitude; // lattitude i longitude
int d; // smjer
unsigned short sentences = 0, failed = 0;

//ziroskop MPU-6050 (GY-521)
const int MPU_addr1 = 0x68;
float xa, ya, za, kotrljanje, nagib;


// Interrupt pin
const byte interruptPin = 1; // 1, 4 interrupts na wifi 1010

//Time
unsigned long sadaV = 0;
unsigned long lastV = 0;
unsigned long provjeraV = 0;
unsigned long lastCrtajV = 0;

// radijus kotaca (sa gumom) je 35cm, o=2rPi
float opseg = 2*PI*0.35; //PI je predefiniran od arduina
float brzina = 0;
float put = 0;


// boolovi
bool provjera = false;
bool nijeStao = true;
bool pristup = false; // rfid
bool crtaj = true; // lcd

//digitalni pinovi
const int piezo = 5;

void setup() {
  //MPU-6050
  Wire.begin();
  Wire.beginTransmission(MPU_addr1);                 // pokreni slave adresu (68)
  Wire.write(0x6B);                                  // napravi reset (postavi 0 u 6B registar)
  Wire.write(0);
  Wire.endTransmission(true);

  Serial.begin(9600);
  Serial1.begin(9600); // rx i tx sa gpsom
  while (!Serial);
  
  // ukljuci WiFi
  enable_WiFi();
  connect_WiFi();

  // Pokreni server na arduinu
  server.begin();
  printWifiStatus();

  // RTC
  rtc.begin();
  do {
    epoch = WiFi.getTime(); // dobi epoch
    brojPokusaja++;
  }
  while ((epoch == 0) && (brojPokusaja < maxPokusaji));
    if (brojPokusaja == maxPokusaji) {
    Serial.print("NTP nije reachable!!");
    while (1);
    }
 
    else {
    Serial.print("Epoch primljen: ");
    Serial.println(epoch);
    rtc.setEpoch(epoch + CET * 60 *60);
    Serial.println();
    }
  initRealTime(); // inicijalizacija gotova
  Serial.println("Online datum i vrijeme: " + datum() + vrijeme());
  //rfid
  SPI.begin();          // Pokreni SPI sabirnicu
  mfrc522.PCD_Init();   // Inicijaliziraj MFRC522

  //Interrupt
  pinMode(interruptPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(interruptPin), magnet, FALLING);

  lastV = millis();
  // LCD(128x64)
  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, LOW);
  delay(200);
  digitalWrite(CS_PIN, HIGH);
  display.begin();
  display.clearDisplay();
  display.display();
  display.setCursor(0,0);
  digitalWrite(CS_PIN, LOW);
}

void loop() {
if (pristup){
  gps.f_get_position(&lat, &lon);
  Serial.print("LATITUDE: ");
  print_float(lat, TinyGPS::GPS_INVALID_F_ANGLE, 10, 6);
  Serial.println(" ");
  Serial.print("LONGITUDE: "); 
  print_float(lon, TinyGPS::GPS_INVALID_F_ANGLE, 11, 6);
  Serial.println(" ");

  Serial.print("altitude: ");
  print_float(gps.f_altitude(), TinyGPS::GPS_INVALID_F_ALTITUDE, 7, 2);
  Serial.println(" ");
  pametanDelay(1000);

  Wire.beginTransmission(MPU_addr1);
  Wire.write(0x3B);  // pocetna adresa registra (accelerometer)
  Wire.endTransmission(false); //restart za citanje
  Wire.requestFrom(MPU_addr1, 6); //dobi 6 byteova za citanje
  int t = Wire.read();
  xa = (t << 8) | Wire.read();
  t = Wire.read();
  ya = (t << 8) | Wire.read();
  t = Wire.read();
  za = (t << 8) | Wire.read();
  // formula: https://wiki.dfrobot.com/How_to_Use_a_Three-Axis_Accelerometer_for_Tilt_Sensing
  kotrljanje = atan2(ya , za) * 180.0 / PI;
  nagib = atan2(-xa , sqrt(ya * ya + za * za)) * 180.0 / PI; //kotrljanje je vec accountano

  provjeraV = millis(); // vrijeme za provjeru da li bicikl stoji
  if((provjeraV - lastV > 3000) && nijeStao){
    nijeStao = false;
    brzina = 0;
  }
  if(provjera){
      nijeStao = true;
      provjera = false;
      brzina = 3.6 * (opseg/((sadaV-lastV)/1000.0)); //brzina u km/h
      Serial.println(brzina);
      Serial.println(sadaV-lastV);
      lastV = sadaV;
    }
  if(provjera){
      nijeStao = true;
      provjera = false;
      brzina = 3.6 * (opseg/((sadaV-lastV)/1000.0)); //brzina u km/h
      lastV = sadaV;
    }
    if(provjeraV - lastCrtajV > 1000){
      initRealTime();
      put += (brzina/3.6);
      lastCrtajV = millis();
      crtaj = false;
      display.clearDisplay();
      // brzina
      display.setCursor(0, 14);
      display.print("Brzina: ");
      display.print(brzina);
      display.print(" km/h");
      display.setCursor(0, 23);
      // vrijeme
      display.print("Vrijeme: ");
      display.print(vrijeme());
      display.setCursor(0, 32);
      display.print("Datum: ");
      display.print(datum());
      // kotrljanje
      display.setCursor(0,41);
      display.print("Kotrljanje: ");
      display.print(kotrljanje);
      display.setCursor(0,50);
      display.print("Nagib: ");
      display.print(nagib);
      digitalWrite(CS_PIN, HIGH);
      display.display();
      digitalWrite(CS_PIN, LOW);
    }
  }

  else{
    trazenjeRFIDa();
  }

  client = server.available(); //pokreni web stranicu
  if (client) {
    webStranica();
  }
}

void printWifiStatus() {
  // SSID mreze na koju je arduino spojen
  Serial.print("SSID: ");
  Serial.println(WiFi.SSID());

  // IP adresa arduina!
  IPAddress ip = WiFi.localIP();
  Serial.print("IP adresa: ");
  Serial.println(ip);

  // Jacina primljenog signala
  long rssi = WiFi.RSSI();
  Serial.print("Jacina signala(RSSI):"); //RSSI - Received Signal Strength Indicator (decibel po milivatu) ISPOD 70 je odlicno
  Serial.print(rssi);
  Serial.println(" dBm");

  Serial.print("Adresa stranice: http://");
  Serial.println(ip);
}

void enable_WiFi() {
  // provjeri za WiFi module
  if (WiFi.status() == WL_NO_MODULE) {
    Serial.println("Komunikacija neuspjesna");
    // nemoj dalje
    while (true);
  }

  String fv = WiFi.firmwareVersion();
  if (fv < "1.0.0") { //provjerava firmware verziju
    Serial.println("Stari firmware");
  }
}

void connect_WiFi() {
  // pokusaj spajanja na WiFi mrezu
  while (status != WL_CONNECTED) {
    // Spajanje na WPA/WPA2 mrezu (promjeni liniju za open ili WEP mrezu)
    status = WiFi.begin(ssid, pass);

    // pricekaj za vezu
    delay(10000);
  }
}

void webStranica() {
  if (client) {                             // provjera clienta
    Serial.println("Novi client");
    String linija = "";                     // make a String to hold incoming data from the client
    while (client.connected()) {            // loop while the client's connected
      if (client.available()) {             // if there's bytes to read from the client,
        char c = client.read();             // citaj byte
        Serial.write(c);
        if (c == '\n') {                    // provjera za iducu liniju
          // Ako je linija prazna onda dobis 2 nove linije za redom
          // Kraj HTTP requesta, salji odgovor
          if (linija.length() == 0) {

            // HTTP headeri uvijek pocinju response codeom (npr. HTTP/1.1 200 OK) i content typeom pa praznom linijom
            client.println("HTTP/1.1 200 OK");
            client.println("Content-type:text/html");
            client.println();
           
            client.print(R"rawliteral(
              <head> 
              <script 
                type="text/javascript"
                src="http://maps.google.com/maps/api/js?sensor=false"> 
              </script>
            </head>
            )rawliteral");

            client.print(R"rawliteral(
            <body>
              <div id="map" style="width: 40vh; height: 40vh; margin: auto;"></div>
              <script type="text/javascript">
                var myOptions = {
                  zoom: 8,
                  center: new google.maps.LatLng()rawliteral");

            print_float_web(lat, TinyGPS::GPS_INVALID_F_ANGLE, 10, 6);
            client.print(", ");
            print_float_web(lon, TinyGPS::GPS_INVALID_F_ANGLE, 11, 6);

            client.print(R"rawliteral(),
                  mapTypeId: google.maps.MapTypeId.ROADMAP
                };
                var map = new google.maps.Map(document.getElementById("map"), myOptions);
              </script>
            </body>
            )rawliteral");
            client.print("<div style = \"text-align: center; font-size: 3vh;>\"");
            client.print("GPS lokacija: <br>");
            client.print("Latituda: <br>");
            print_float_web(lat, TinyGPS::GPS_INVALID_F_ANGLE, 10, 6);
            client.print("<br>");
            client.print("Longituda: <br>");
            print_float_web(lon, TinyGPS::GPS_INVALID_F_ANGLE, 11, 6);
            client.print("<br>");
            client.print("Nadmorska visina: <br>");
            print_float_web(gps.f_altitude(), TinyGPS::GPS_INVALID_F_ALTITUDE, 7, 2);
            client.print(" m<br>");
            int refreshProvjera = analogRead(A1);
            client.print("Random citanje sa analagnog pina (provjera refresha): "); // Provjera je li se refreshala stranica
            client.print(refreshProvjera);
            client.print("<br>");
            client.print("Brzina: ");
            client.print(brzina);
            client.print(" km/h");
            client.print("<br>");
            client.print("Ukupan put: ");
            client.print(put);
            client.print(" m");
            client.print("<br></div>");
            // The HTTP odgovor zavrsava sa praznom linijom
            client.println();
            // izadi iz petlje
            break;
          }
          else {
            linija = ""; // ako dobis novu liniju se ocisti linija
          }
        }
        else if (c != '\r') {    // sve osim carriage return charactera
          linija += c;
        }
      }
    }
    // zatvori vezu
    client.stop();
    Serial.println("Client disconnected");
  }
}
static void pametanDelay(unsigned long ms) // delay za gps bez zapravo delayanja ostatka koda
{
  unsigned long pocetak = millis();
  do 
  {
    while (Serial1.available())
      gps.encode(Serial1.read());
  } while (millis() - pocetak < ms);
}

static void print_float(float val, float invalid, int len, int prec) // vrijednost vrsta duljina i preciznost
{
  if (val == invalid)
  {
    while (len-- > 1)
      Serial.print('*');
    Serial.print(' ');
  }
  else
  {
    Serial.print(val, prec);
    int vi = abs((int)val);
    int flen = prec + (val < 0.0 ? 2 : 1); // . and -
    flen += vi >= 1000 ? 4 : vi >= 100 ? 3 : vi >= 10 ? 2 : 1;
    for (int i=flen; i<len; ++i)
      Serial.print(' ');
  }
  pametanDelay(0);
}

static void print_float_web(float val, float invalid, int len, int prec)
{
  if (val == invalid)
  {
    while (len-- > 1)
      client.print('*');
    client.print(' ');
  }
  else
  {
    client.print(val, prec);
    int vi = abs((int)val);
    int flen = prec + (val < 0.0 ? 2 : 1); // . and -
    flen += vi >= 1000 ? 4 : vi >= 100 ? 3 : vi >= 10 ? 2 : 1;
    for (int i=flen; i<len; ++i)
      client.print(' ');
  }
}

void initRealTime() {
  godina = rtc.getYear(); // samo 2 broja
  mjesec = rtc.getMonth();
  dan = rtc.getDay();
  sat = rtc.getHours();
  minuta = rtc.getMinutes();
  sekunda = rtc.getSeconds();
}

void magnet(){
  unsigned long t = millis();
  if (t - sadaV >= 40) {   // ignoriraj ako je preblizu prethodnom, da je 50 brzina bi bila 80 km/h...
    sadaV = t;
    provjera = true;
  }
}

void alarm(){
  brzina = 3.6 * (opseg/((sadaV-lastV)/1000.0)); //brzina u km/h
      if (brzina > 1.0){
      // lcd.setCursor(0,1);
      // lcd.print("Otkljucaj bicikl");
      Serial.println("Uslo u alarm");
      tone(piezo, 3000);
    }
  provjera = false;
  lastV = sadaV;
}

void trazenjeRFIDa(){
  while(!pristup){
    // Provjeri da li se bicikl ne dozvoljeno krece
    if (provjera){
      alarm();    
      }
    // Trazi nove kartice
    Serial.println("Ovdje sam");
    if ( ! mfrc522.PICC_IsNewCardPresent()) 
    {
      continue;
    }
    // Odaberi jednu od kartica
    if ( ! mfrc522.PICC_ReadCardSerial()) 
    {
      continue;
    }
    // Prikazi UID na serial monitor
    // Serial.print("UID: ");
    String content= "";
    byte letter;
    for (byte i = 0; i < mfrc522.uid.size; i++) 
    {
      /* Ako trebas u serialu pogledat karticu
      Serial.print(mfrc522.uid.uidByte[i] < 0x10 ? " 0" : " ");
      Serial.print(mfrc522.uid.uidByte[i], HEX);
      */
      content.concat(String(mfrc522.uid.uidByte[i] < 0x10 ? " 0" : " "));
      content.concat(String(mfrc522.uid.uidByte[i], HEX));
    }
    content.toUpperCase();
    if (content.substring(1) == "BA 3E 5A 19" || content.substring(1) == "B6 E0 F1 F7" ) // Provjeri UID za oba kljuca (ako stavis neki drugi onda ce pristup bit odbijen)
    {
      Serial.println("Pristup autoriziran");
      pristup = true;
      tone(piezo, 0, 1);
      delay(1000);
    }
  
  else{
      Serial.println("Pristup odbijen");
      delay(2000);
    }
  }
}

String datum(){
  String dat = "20" + String(godina) + "." + String(mjesec) + "." + String(dan) + ".";
  return dat;
}
String vrijeme(){
  String vri = String(sat) + ":" + String(minuta) + ":" + String(sekunda);
  return vri;
}