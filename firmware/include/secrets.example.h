#pragma once
// Pulse Dynamics - private network configuration.
// Copy this file to secrets.h and fill in your own values.
// secrets.h is listed in .gitignore and must never be committed.

const char*    WIFI_SSID     = "your-hotspot-name";
const char*    WIFI_PASSWORD = "your-hotspot-password";
const char*    SERVER_IP     = "192.168.1.100";   // IP of the computer running the dashboard server
const uint16_t SERVER_PORT   = 3000;
const char*    DEVICE_KEY    = "change-me";       // must match DEVICE_KEY in the dashboard server
