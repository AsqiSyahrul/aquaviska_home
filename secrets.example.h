#ifndef SECRETS_H
#define SECRETS_H

// ==========================================
// KONFIGURASI JARINGAN SELULER & MQTT
// ==========================================
#define SIM_APN         "internet"
#define MQTT_SERVER     "103.103.21.203"
#define MQTT_PORT       1883
#define MQTT_USER      "<GANTI_USER_MQTT>"
#define MQTT_PASSWORD   "<GANTI_PASSWORD_MQTT_KUAT_UNIK>"

// ==========================================
// KREDENSIAL MODE MAINTENANCE WEB OTA (LOKAL)
// ==========================================
// Password SoftAP WPA2 WAJIB minimal 8 karakter.
#define OTA_AP_SSID     "AQUAVISKA-OTA-AQU001"
#define OTA_AP_PASS     "<GANTI_PASSWORD_OTA_AP>"

// Login HTTP Basic Auth sisi server ESP32 untuk halaman Web OTA
#define OTA_USER        "<GANTI_USER_OTA>"
#define OTA_PASS        "<GANTI_PASSWORD_OTA>"

#endif