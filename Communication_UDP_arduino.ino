#include <SPI.h> 
#include <Wire.h>
#include <WiFiNINA.h>
#include <WiFiUdp.h>
#include <Adafruit_AHTX0.h>
#include "ScioSense_ENS160.h"

// --- Configuration Wi-Fi ---
// ATTENTION: Utilisez const char* pour les chaînes de caractères statiques.
char ssid[] = "xxx";         // Nom de votre réseau Wi-Fi
char password[] = "xxx"; // Votre mot de passe Wi-Fi
int status = WL_IDLE_STATUS;

// --- Configuration UDP ---
const IPAddress remoteIp(255, 255, 255, 255); // IP de la machine que vous voulez atteindre (vous pouvez laisser en broadcast)
const unsigned int remotePort = 60002; // Choix arbitraire de port à renseigner dans votre simulink

WiFiUDP Udp; 

// --- Capteurs ---
Adafruit_AHTX0 aht; // Capteur de température + humidité (non utilisé ici)
ScioSense_ENS160 ens160(ENS160_I2CADDR_1); // Capteur de eCO2

// Variables
sensors_event_t humidityEvent, tempEvent;
uint16_t eco2Value = 0; 

void setup() {
  Serial.begin(115200);
  while (!Serial) {}

  // Connexion WiFi
  Serial.print("Connexion au WiFi...");
  
  status = WiFi.begin(ssid, password); 
  while (status != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
    status = WiFi.status();
  }
  
  Serial.println("\nWiFi connecte!");
  Serial.print("Adresse IP locale: ");
  Serial.println(WiFi.localIP());

  // Demarrer l'UDP
  Udp.begin(remotePort);

  // Initialisation des capteurs (permet de détecter les erreurs de cablage)
  if (!aht.begin()) {
    Serial.println("Erreur: AHT21 non detecte!");
    while (1);
  }
  Serial.println("AHT21 initialise.");

  if (!ens160.begin()) {
    Serial.println("Erreur: ENS160 non detecte!");
    while (1);
  }
  // Configuration de l'ENS160 en mode standard
  ens160.setMode(ENS160_OPMODE_STD);
  Serial.println("ENS160 initialise.");
}

void loop() {
  // Lecture des donnees environnementales (necessaire pour l'ENS160)
  aht.getEvent(&humidityEvent, &tempEvent);

  // Lecture ENS160
  if (ens160.available()) {
    // Fournir les donnees de temperature et d'humidite a l'ENS160 pour une meilleure precision
    ens160.set_envdata(tempEvent.temperature, humidityEvent.relative_humidity);
    ens160.measure(true);
    
    // Recuperer la valeur eCO2 (uint16_t)
    eco2Value = (uint16_t)ens160.geteCO2();
    
    // Contrainte de la valeur dans la plage réaliste de [300ppm, 1000ppm]
    if (eco2Value < 300) eco2Value = 300; 
    if (eco2Value > 1000) eco2Value = 1000;
  }

  // Preparation du buffer pour l'envoi (2 octets : uint16_t)
  byte buffer[sizeof(eco2Value)];
  // Copie des octets bruts de la variable dans le buffer
  memcpy(buffer, &eco2Value, sizeof(eco2Value)); 

  //Envoi du paquet UDP
  Udp.beginPacket(remoteIp, remotePort);
  Udp.write(buffer, sizeof(buffer)); // Envoi des 2 octets
  Udp.endPacket();

  // Visualisation des données envoyées
  Serial.print("eCO2 envoye: ");
  Serial.print(eco2Value);
  Serial.println(" ppm");
  
  delay(10); // Envoi toutes les 100 ms
}