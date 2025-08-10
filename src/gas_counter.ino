/* --------------------------------------------------------------------------------------------------------
 * Gaszaehler mit Cam
 * 
 * Matthias Schnell
 * 
 * gas_cam_v1, 11.02.2020     # Ersterstellung auf Basis wasserzaehler v3
 * gas_cam_v2, 21.02.2020     # Sendet Rate und hourly count
 * gas_cam_v3, 23.02.2020     # Korrektur Hourly count, Rate "0" nach definierter Zeit, 
 *                              Vorbereitung Weiterzählen bei jedem Puls
 * --------------------------------------------------------------------------------------------------------
 * Software resources
 * 
 * MQTT
 *  based on example mqtt_esp8266.ino
 *  PubSubClient by Nick O'Leary
 *  PubSubClient.h https://pubsubclient.knolleary.net/
 *
 * WIFI
 *  ESP8266WiFi.h & WifiUDP.h: https://github.com/ekstrand/ESP8266wifi
 *
 * Camera
 *  https://github.com/espressif/esp32-camera
 *
 * OTA
 *  based on example BasicOTA.ino
 *  ArduinoOTA.h  https://github.com/esp8266/Arduino/tree/master/libraries/ArduinoOTA 
 *  
 * NTP time client
 *  based on example simplestesp8266clock.ino
 *  Time.h & TimeLib.h:  https://github.com/PaulStoffregen/Time
 *  Timezone.h: https://github.com/JChristensen/Timezone
 *  NTPClient.h: https://github.com/arduino-libraries/NTPClient
 * --------------------------------------------------------------------------------------------------------
 * 
 * Hardware Setup
 *
 * esp32 AI Tinker modul
 * with camera OV2640
 * reed contact connected to GPIO 13 
 * --------------------------------------------------------------------------------------------------------
 *  
 * flash settings
 *  Board: ESP32 Wrover Module
 *  Upload Speed: 512000
 *  Flash Frequency: 40MHz
 *  Flash Mode QIO
 *  Partition Scheme: Default 4mB with spiffs (1.2MBB APP/1.5MB SPIFFS)
 *  Core Debug Level : keine
 *  Port: COM6 oder IP
 *    
 */

//---------------------------------------------------------------------------------------------------------
//used libraries

#include <WiFi.h>
#include <ESPmDNS.h>
#include <WiFiUdp.h>

#include <ArduinoOTA.h>

#include <PubSubClient.h>
//#include <String.h>

#include "esp_camera.h"
#include "sensor.h"
#include "Arduino.h"
#include "soc/soc.h"           // Disable brownour problems
#include "soc/rtc_cntl_reg.h"  // Disable brownour problems
#include "driver/rtc_io.h"

#include <NTPClient.h>
#include <TimeLib.h>
#include <Timezone.h>

#include <Preferences.h>
#include "esp_system.h"

//---------------------------------------------------------------------------------------------------------
//device settings
//------------------------------------------
//Watchdog
const long wdtTimeout = 60*1000;  //time in ms to trigger the watchdog
hw_timer_t *timer = NULL;
long rebootCounter;

//Prefences/EEPROM 
Preferences prefs;

//WIFI
const char* ssid = "lonco_az";
const char* password = "84711999814229148331";
WiFiClient espClient;

//------------------------------------------
// Define NTP properties
#define NTP_OFFSET   60 * 60      // In seconds
#define NTP_INTERVAL 10*60 * 1000    // In miliseconds
#define NTP_ADDRESS  "192.168.188.1"  // change this to whatever pool is closest (see ntp.org), here set to IP of FritzBox
//#define NTP_ADDRESS  "0.pool.ntp.org"  // change this to whatever pool is closest (see ntp.org), here set to IP of FritzBox

// Set up the NTP UDP client
WiFiUDP ntpUDP;
NTPClient timeClient(ntpUDP, NTP_ADDRESS, NTP_OFFSET, NTP_INTERVAL);

//------------------------------------------
//MQTT
#define MQTT_client client
#define MQTT_ProcessMessages callback
const char* mqtt_server = "192.168.188.59";           // address of MQTT broker
PubSubClient MQTT_client(espClient);
#define MQTTBlockSize 1024                            // size of packages/chunks üfr sending picture

const char* tp_update = "gas/set/update";
const char* tp_info = "gas/get/info";               // send information on status, counters, etc
const char* tp_pic = "gas/pic/info";                     // topics
const char* tp_data = "gas/pic/data";
const char* tp_chunks = "gas/pic/chunks";
const char* tp_chunk_num = "gas/pic/chunk_num";
const char* tp_last_pic = "gas/get/lastpic";        // time of last picture send
const char* tp_loop = "gas/set/loop";                     // set time for picture loop in seconds
const char* tp_loop_actual = "gas/get/loop";        // get the current time for picture loops
const char* tp_restart = "gas/set/restart";                     // set time for restart loop in seconds
const char* tp_restart_actual = "gas/get/restart";        // get the current time for restart loops
const char* tp_LED = "gas/set/led";        // set duty cycle
const char* tp_rate="gas/get/rate";
const char* tp_hourCnt="gas/get/hourly";     
const char* tp_pulse="gas/get/pulse";             // flag 1 set when picture is initiated by pulse, else 0

String pld_str;                                       // helping string
char payload[512];

//------------------------------------------
// camera
// Pin definition for CAMERA_MODEL_AI_THINKER
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

//------------------------------------------
// flash LED
int freq = 5000;
int ledChannel = 7;
int res = 8;
const int flashLED = 4;
uint8_t dutyCycle = 128;

//------------------------------------------
// reed input
#define REED GPIO_NUM_13
int ActInput=1;
int PrevInput=1;

//------------------------------------------
// counter variables
int lastHour;
long t_lastCnt;
int cnt_act;
int cnt_old;
  
//------------------------------------------
//loops and state variables
long lastPictureLoop;                         // time of taking last picture          
long dPictureLoop;                            // minimum time between pictures in ms
const long dPictureLoopDefault = 30*60*1000 ; 
const long dPictureLoopMin     = 10*1000 ;

long lastReed;                  //The time of last check of reed contact
const int dReed = 300;          //The frequency of check of reed contact

long lastRate;                  // time performing last rate calculation without pulse
const int dRate = 6*60*1000;    // recalculate rate if no pulse set every 360sec, i.e. min. 0.1m³/h

long lastDelay;         
const int dDelay = 5000;
boolean lastDelayDone;

long lastWLANconnected;
const long maxWLANtimeout = 10*60*1000;

long lastInfo;                         // last time sending information data
int dInfo = 30*1000;                   // intervall between sending information data 

String CamState;

long lastRestart;                               // time of last Boot/restart
long dRestart;                                  // reboot every xx ms
const long dRestartDefault = 24*60*60*1000;     // default reboot every 24h

//----------------------------------------------------------------------------------------------
//          HELPING Functions
//----------------------------------------------------------------------------------------------
// actual time and date formatted as string, i.e. 20:17  26.3.2018
String ActDateTimeStr(){
    String d;
    d = "";
    d += hour();    d += ":";
    if(minute() < 10)  // add a zero if minute is under 10
      d += "0";
    d += minute();  d += ":";
    if(second() < 10)  // add a zero if second is under 10
      d += "0";
    d += second();  d += "  ";
    d += day();     d += ".";
    d += month();    d += ".";
    d += year();
    return d;
}

// format seconds to hh:mm:ss 
String Seconds2TimeStr(long t ){
    String d;
    d = "";
    int h = t / 3600 ;
    d += String (h); d += ":";
    int m = (t % 3600) / 60;
    if(m < 10)  // add a zero if minute is under 10
      d += "0";
    d += String(m);  d += ":";
    int s = t % 60;
    if(s < 10)  // add a zero if second is under 10
      d += "0";
    d += String(s);
    return d;
}
// watchdog function --> reboot
void IRAM_ATTR resetModule() {
  ets_printf("reboot\n");
  esp_restart();
}
//----------------------------------------------------------------------------------------------
//          MQTT Functions
//----------------------------------------------------------------------------------------------
void MQTT_SendInfos() {
    
    pld_str = String(dPictureLoop/1000); 
    pld_str.toCharArray(payload, 256);
    MQTT_client.publish(tp_loop_actual, payload);   
    Serial.print("MQTT send: ["); Serial.print(tp_loop_actual); Serial.print("] "); Serial.println(payload);

    pld_str = String(dRestart/1000); 
    pld_str.toCharArray(payload, 256);
    MQTT_client.publish(tp_restart_actual, payload);   
    Serial.print("MQTT send: ["); Serial.print(tp_restart_actual); Serial.print("] "); Serial.println(payload);
    
    timeClient.update();
    pld_str  = "version: gas_cam_v3, 23.02.2020 \n";
    pld_str += "device time : " + ActDateTimeStr() + "\n";
    pld_str += "Connected since " + Seconds2TimeStr(lastWLANconnected/1000) + " (h:mm:ss) \n";
    pld_str += "IP " + WiFi.localIP().toString() + " at " + ssid + " with RSSI " + String(WiFi.RSSI()) + "\n";
    pld_str += "next pic         : " + Seconds2TimeStr((dPictureLoop - millis() + lastPictureLoop )/1000) + " (h:mm:ss) \n";
    pld_str += "scheduled restart: " + Seconds2TimeStr((dRestart - millis() + lastRestart )/1000) + " (h:mm:ss) \n";
    pld_str += "reboot counter: " + String(rebootCounter) +"\n";
    pld_str += CamState;
    pld_str.toCharArray(payload, 512);
    MQTT_client.publish(tp_info, payload);
    Serial.print("MQTT send: ["); Serial.print(tp_info); Serial.print("] "); Serial.println(payload);
}
//----------------------------------------------------------------------------------------------
// send rate value
void MQTT_SendRate(float rate) {
    pld_str = String(rate,3); 
    pld_str.toCharArray(payload, 256);
    MQTT_client.publish(tp_rate, payload);   
    Serial.print("MQTT send: ["); Serial.print(tp_rate); Serial.print("] "); Serial.println(payload);  
}
//----------------------------------------------------------------------------------------------
// send pulse state (1 : picture iniated by reed contact/pulse, 0: picture iniated because time dPictureLoop elapsed)
void MQTT_SendPulse(int pulse) {
    pld_str = String(pulse); 
    pld_str.toCharArray(payload, 256);
    MQTT_client.publish(tp_pulse, payload);   
    Serial.print("MQTT send: ["); Serial.print(tp_pulse); Serial.print("] "); Serial.println(payload);  
}
//----------------------------------------------------------------------------------------------
// send hourly count
void MQTT_SendHourCnt(float hourCnt) {
    pld_str = String(hourCnt, 2); 
    pld_str.toCharArray(payload, 256);
    MQTT_client.publish(tp_hourCnt, payload);   
    Serial.print("MQTT send: ["); Serial.print(tp_hourCnt); Serial.print("] "); Serial.println(payload);  
}
//----------------------------------------------------------------------------------------------
//processing received MQTT-data
void MQTT_ProcessMessages(char* tp, byte* pld, unsigned int length) {
  
  Serial.print("MQTT received : [");
  Serial.print(tp);  Serial.print("]   ");
  pld_str="";                               // convert pld into string
  for (int i = 0; i < length; i++) {
    pld_str += (char)pld[i];
    Serial.print((char)pld[i]);
  }
  Serial.println();
  if (strcmp(tp,tp_loop)==0) {
    dPictureLoop = pld_str.toInt()* 1000;
    if (dPictureLoop < dPictureLoopMin) { dPictureLoop = dPictureLoopMin; }
    prefs.putLong("picture", dPictureLoop);
    Serial.print("MQTT: loop time set to ");  Serial.println (String(dPictureLoop/1000));
    MQTT_SendInfos();
  } 
  if (strcmp(tp,tp_restart)==0) {
    dRestart = pld_str.toInt()* 1000;
    if (dRestart < 30000) { dRestart = 30000; }
    lastRestart = millis();
    prefs.putLong("restart", dRestart);
    Serial.print("MQTT: restart time set to ");  Serial.println (String(dRestart/1000));
    MQTT_SendInfos();
  }   
  if (strcmp(tp,tp_update)==0) {
    MQTT_SendInfos();
    GetPicture();
    lastPictureLoop=millis();
  } 
  if (strcmp(tp,tp_LED)==0) {
    int tmp = pld_str.toInt();
    dutyCycle = uint8_t(tmp);
    Serial.print("dutyCycle set to :"); Serial.println(dutyCycle);
  } 
}
//----------------------------------------------------------------------------------------------
void MQTT_reconnect() {
  // Loop until we're reconnected
  while (!MQTT_client.connected()) {
    Serial.print("Attempting MQTT connection...");
    // Attempt to connect
    if (MQTT_client.connect("ESP32Client_gascam")) {
      Serial.println("connected");
      // Once connected, publish an announcement...
      MQTT_client.publish("outTopic", "hello world");
      // ... and resubscribe
      MQTT_client.subscribe(tp_loop);   // set time between pictures 
      MQTT_client.subscribe(tp_update);   // force sending data and picture 
      MQTT_client.subscribe(tp_restart);   // set time for restart 
      MQTT_client.subscribe(tp_LED);   // set duty cycle LED 
    } else {
      Serial.print("failed, rc=");
      Serial.print(MQTT_client.state());
      Serial.println(" try again in 5 seconds");
      // Wait 5 seconds before retrying
      delay(5000);
    }
  }
}
//----------------------------------------------------------------------------------------------
//          SETUP Functions
//----------------------------------------------------------------------------------------------
// Connect to wifi
void WifiConnect() {
  Serial.println("");   Serial.print("Connecting to ");   Serial.print(ssid);
  WiFi.begin(ssid, password);
  long wifiTryConnect = millis();
  while ((WiFi.status() != WL_CONNECTED)  && (millis()-wifiTryConnect < 60*1000) )
  { 
    Serial.print("."); 
    delay(200);   
  }
  if (WiFi.status() != WL_CONNECTED) { ESP.restart(); }
  Serial.println("");  Serial.print("Connected to WiFi at ");  Serial.print(WiFi.localIP());  Serial.println("");
  delay(500);
  lastWLANconnected = millis();
} 
//------------------------------------------
// do OTA Update
void DoArduinoOTA() {
  // Port defaults to 8266
  // ArduinoOTA.setPort(8266);

  // Hostname defaults to esp8266-[ChipID]
  ArduinoOTA.setHostname("gas_cam");

  // No authentication by default
  // ArduinoOTA.setPassword("admin");

  // Password can be set with it's md5 value as well
  // MD5(admin) = 21232f297a57a5a743894a0e4a801fc3
  // ArduinoOTA.setPasswordHash("21232f297a57a5a743894a0e4a801fc3");
  
  ArduinoOTA
    .onStart([]() {
      String type;
      if (ArduinoOTA.getCommand() == U_FLASH)
        type = "sketch";
      else // U_SPIFFS
        type = "filesystem";

      // NOTE: if updating SPIFFS this would be the place to unmount SPIFFS using SPIFFS.end()
      Serial.println("Start updating " + type);
    })
    .onEnd([]() {
      Serial.println("\nEnd");
    })
    .onProgress([](unsigned int progress, unsigned int total) {
      Serial.printf("Progress: %u%%\r", (progress / (total / 100)));
    })
    .onError([](ota_error_t error) {
      Serial.printf("Error[%u]: ", error);
      if (error == OTA_AUTH_ERROR) Serial.println("Auth Failed");
      else if (error == OTA_BEGIN_ERROR) Serial.println("Begin Failed");
      else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
      else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
      else if (error == OTA_END_ERROR) Serial.println("End Failed");
    });

  ArduinoOTA.begin();

}
//------------------------------------------
void SetupCamera() {
  Serial.println("starting cam: ");
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG; 
  
  if(psramFound()){
    config.frame_size = FRAMESIZE_SVGA; // FRAMESIZE_ + QVGA|CIF|VGA|SVGA|XGA|SXGA|UXGA
    config.jpeg_quality = 8;
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_VGA;
    config.jpeg_quality = 12;
    config.fb_count = 1;
  }
  
  // Init Camera
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x", err);
    CamState="Camera init failed with error  " + String(err);
    return;
  }

  CamState="Camera started successfully";
}
//------------------------------------------
void SetNTPtime() {  

    unsigned long epochTime =  timeClient.getEpochTime();
    // convert received time stamp to time_t object
    time_t local, utc;
    utc = epochTime;

    // Then convert the UTC UNIX timestamp to local time
    TimeChangeRule deST = {"deS", Last, Sun, Mar, 2, +60};  //UTC 3 hours - change this as needed "summer"
    TimeChangeRule deDT = {"deD", Last, Sun, Oct, 2, +0};   //UTC 2 hours - change this as needed "winter"
    Timezone deTime(deST, deDT);
    local = deTime.toLocal(utc);
    setTime(local); 
}


//----------------------------------------------------------------------------------------------
//          LOOP Functions
//----------------------------------------------------------------------------------------------
// get picture

void GetPicture() {
  
    //digitalWrite(4, HIGH);   //LED einschalten
    ledcWrite(ledChannel, dutyCycle);
    
    delay(2000);
   
    camera_fb_t * fb = NULL;
    
    // Take Picture with Camera
    fb = esp_camera_fb_get();  
    if(!fb) {         
      Serial.println("Camera capture failed");         
      CamState="Camera capture failed";
      return;       
    }
    CamState="Camera capture ok";
       
    uint8_t * mybuf = fb->buf;
    uint16_t mylen = fb->len;
    pld_str = ActDateTimeStr() + "; size: " + String(mylen) + " bytes; " + String(fb->width) + "x" + String(fb->height) + " Pixel";
    pld_str.toCharArray(payload, 256);
    MQTT_client.publish(tp_pic, payload); 
    Serial.print("MQTT send: ["); Serial.print(tp_info); Serial.print("] "); Serial.println(payload);
    
    uint8_t chunks = mylen/MQTTBlockSize + 1;
    String(chunks).toCharArray(payload,10);
    MQTT_client.publish(tp_chunks, payload); 
    Serial.print("MQTT send: ["); Serial.print(tp_chunks); Serial.print("] "); Serial.println(payload);

    for (uint8_t i = 1; i <= chunks; i++) {
      String(i).toCharArray(payload,10);
      MQTT_client.publish(tp_chunk_num, payload); 
      Serial.print("MQTT send: ["); Serial.print(tp_chunk_num); Serial.print("] "); Serial.println(payload);
      if (i == chunks) {
        MQTT_client.publish(tp_data, mybuf+(i-1)*MQTTBlockSize, mylen%MQTTBlockSize); 
        String(mylen%MQTTBlockSize).toCharArray(payload,10);
        Serial.print("MQTT send: ["); Serial.print(tp_data); Serial.print("] "); Serial.print(payload); Serial.println(" bytes"); 
      } else {
        MQTT_client.publish(tp_data, mybuf+(i-1)*MQTTBlockSize, MQTTBlockSize); 
        String(MQTTBlockSize).toCharArray(payload,10);
        Serial.print("MQTT send: ["); Serial.print(tp_data); Serial.print("] "); Serial.print(payload); Serial.println(" bytes"); 

      }
    }
  
    esp_camera_fb_return(fb); 
    
    // Turns off the ESP32-CAM white on-board LED (flash) connected to GPIO 4
    //digitalWrite(4, LOW);
    ledcWrite(ledChannel, 0);
    
    pld_str = "last picture send at " + ActDateTimeStr();
    pld_str.toCharArray(payload, 256);
    MQTT_client.publish(tp_last_pic, payload); 
    Serial.print("MQTT send: ["); Serial.print(tp_last_pic); Serial.print("] "); Serial.println(payload);    
    yield();
}
//------------------------------------------
// loop getting pictures minimum every dPictueLoop ms
void PictureLoop() {
  if( millis() - lastPictureLoop > dPictureLoop) {
    MQTT_SendPulse(0);
    GetPicture();
    lastPictureLoop=millis();
  }  
}
//------------------------------------------
// loop getting pictures minimum every dPictueLoop ms
void DelayLoop() {
  if ( (millis() - lastDelay > dDelay) && !(lastDelayDone) ){
    GetPicture();
    lastDelayDone =  true;
  }  
}
//------------------------------------------
//Loop alive
void InfoLoop() {
   if( millis() - lastInfo > dInfo ) {
      MQTT_SendInfos();
      lastInfo=millis();
   }
}
//------------------------------------------
//Loop restart
void RestartLoop() {
   if( millis() - lastRestart > dRestart ) {
      MQTT_SendInfos();
      delay(100);
      ESP.restart();
      lastRestart=millis();
   }
}
//------------------------------------------
//Loop recalculate rate
void RateLoop() {
   if( millis() - lastRate > dRate ) {
      if (t_lastCnt - millis() > 50) {                 // avoid division by zero in case of any failure, min time delta = 50ms 
        float rate = 36000.0/(millis() - t_lastCnt);   // rate in m³/h: 0.01m³/cnt * 3600 sec/h * 1000 sec/ms
        MQTT_SendRate(rate);
      }
      lastRate=millis();
   }
}
//------------------------------------------
//Loop hour cnt
void HourLoop() {
   if  (lastHour != hour()) {
      float cnt_hour = (cnt_act - cnt_old)*0.01;
      MQTT_SendHourCnt(cnt_hour);
      cnt_old = cnt_act;
      lastHour = hour();
   }
}
//----------------------------------------------------------------------------------------------
//Loop checking reed contact
void ReedLoop() {
   if( millis() - lastReed > dReed ) {
      ActInput = digitalRead(REED);
      if (ActInput == 0 && ActInput != PrevInput) {
        lastPictureLoop = millis();
        if (t_lastCnt - millis() > 50) {                 // avoid division by zero in case of any failure, min time delta = 50ms 
          float rate = 36000.0/(millis() - t_lastCnt);   // rate in m³/h: 0.01m³/cnt * 3600 sec/h * 1000 sec/ms
          MQTT_SendRate(rate);
        }
        cnt_act+=1;
        MQTT_SendPulse(1);
        lastDelay = millis();
        lastDelayDone = false;
        t_lastCnt = millis();
        lastRate = millis();                            // reset
      }
    PrevInput = ActInput;
    lastReed = millis();
   }
}
//----------------------------------------------------------------------------------------------
//          Setup
//----------------------------------------------------------------------------------------------  
void setup() {

  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0); //disable brownout detector
  
  Serial.begin(115200);

  //Configure INPUT/OUTPUT
  pinMode(REED, INPUT_PULLUP);
  ledcSetup(ledChannel, freq, res);
  ledcAttachPin(flashLED, ledChannel);
  //pinMode(flashLED, OUTPUT);  
  
  WifiConnect();

  DoArduinoOTA();
  
  MQTT_client.setServer(mqtt_server, 1883);
  MQTT_client.setCallback(callback);

  prefs.begin("settings", false);
  delay(10);
  dPictureLoop = prefs.getLong("picture", dPictureLoopDefault);
  dRestart = prefs.getLong("restart", dRestartDefault);
  rebootCounter = prefs.getLong("reboot", 0);
  rebootCounter++;
  prefs.putLong("reboot", rebootCounter);
  
  timer = timerBegin(0, 240, true);                 //timer 0, div 240, EPS wrover modul runs @ 240 Mhz by default
  timerAttachInterrupt(timer, &resetModule, true);  //attach callback
  timerAlarmWrite(timer, wdtTimeout * 1000, false); //set time in us
  timerAlarmEnable(timer);                          //enable interrupt
  
  delay(100);

  timeClient.begin();
  
  while(!timeClient.update()) {   // get NTP time
      timeClient.forceUpdate();
  }
  SetNTPtime();     //Set local time to ESP

    delay(2000);
  SetupCamera();
   
  lastPictureLoop = - dPictureLoop - 1000;    // force get picture at start up
  lastDelay = millis();
  lastDelayDone = true;
 
  lastInfo = - dInfo - 1000;
  lastRestart = millis();

// init count variables
  lastHour = hour();
  t_lastCnt = 0;
  cnt_act = 0;
  cnt_old = 0;
  
}
//----------------------------------------------------------------------------------------------
//          main loop
//----------------------------------------------------------------------------------------------  
void loop() {

  delay(10);
  
  timerWrite(timer, 0);   //reset timer (feed watchdog)
   
  ArduinoOTA.handle();
  
  if (!MQTT_client.connected()) {
      MQTT_reconnect();            
    }
  MQTT_client.loop(); 
    
  PictureLoop();        // take picture if dPictureLoop in sec has passed
  ReedLoop();           // check reed contact and take picture if change occurs
  RateLoop();           // recalculate rate
  DelayLoop();          // 
  HourLoop();           // check and send hourly count  
  InfoLoop();           // send device info regulary
  
  timeClient.update();
  SetNTPtime();         //Set local time to ESP
  
  if ((WiFi.status() == WL_CONNECTED) ) { 
    lastWLANconnected = millis() ;
  }
  else {
    WifiConnect();
  }
  if (millis() - lastWLANconnected > maxWLANtimeout ) { ESP.restart(); }

  RestartLoop();    // preform restart when dRestart passed
}
