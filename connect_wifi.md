# WiFi Connection Setup for Ubuntu with wpa_supplicant

This document explains how to connect to a WiFi network and make the connection persistent across reboots using `wpa_supplicant` instead of NetworkManager when nmcli is not working properly.

## Problem Statement

The `wlan0` interface was showing as "unavailable" in NetworkManager, and `nmcli` commands were failing to connect to WiFi networks. However, the WiFi hardware was functional as confirmed by `iwlist` scans.

## Solution Overview

We bypassed NetworkManager and used `wpa_supplicant` directly with systemd services to manage the WiFi connection persistently.

## Step-by-Step Process

### 1. Verify WiFi Hardware and Scan Networks

First, we confirmed the WiFi hardware was working:

```bash
# Check if WiFi modules are loaded
lsmod | grep -E "(80211|cfg80211|mac80211|wlan|rtl|ath|iwl)"

# Check if WiFi is blocked
rfkill list

# Scan for available networks
sudo iwlist wlan0 scan | grep -E "(ESSID|Signal|Encryption)"
```

**Result:** WiFi hardware was functional, and we could see the target network "Livebox6-B05B".

### 2. Create wpa_supplicant Configuration

Created a configuration file for the specific interface:

```bash
# Create wpa_supplicant configuration with encrypted password
sudo bash -c 'cat > /etc/wpa_supplicant/wpa_supplicant-wlan0.conf << EOL
ctrl_interface=/var/run/wpa_supplicant
update_config=1
country=US

network={
    ssid="Livebox6-B05B"
    psk=5a0fad6d1f20eba1d38e69cae4ffe64b58ec4ba6b302cd2c38432f52a48ba21f
}
EOL'
```

**Note:** The PSK hash was generated using `wpa_passphrase "Livebox6-B05B" "password"`

### 3. Bring Up the Interface

```bash
# Manually bring up the wlan0 interface
sudo ip link set wlan0 up
```

### 4. Start wpa_supplicant

```bash
# Start wpa_supplicant in background mode
sudo wpa_supplicant -B -i wlan0 -c /etc/wpa_supplicant/wpa_supplicant-wlan0.conf
```

**Result:** Connection established successfully (verified with `sudo wpa_cli -i wlan0 status`)

### 5. Obtain IP Address

```bash
# Get IP address via DHCP
sudo dhclient wlan0
```

**Result:** Obtained IP address 192.168.1.77/24

### 6. Make Connection Persistent

#### 6.1 Enable wpa_supplicant Service

```bash
# Enable systemd service for wpa_supplicant
sudo systemctl enable wpa_supplicant@wlan0.service
```

This creates a symlink to automatically start wpa_supplicant for wlan0 on boot.

#### 6.2 Create DHCP Service

Created a custom systemd service to handle DHCP:

```bash
sudo bash -c 'cat > /etc/systemd/system/wlan0-dhcp.service << EOL
[Unit]
Description=DHCP for wlan0
After=wpa_supplicant@wlan0.service
Wants=wpa_supplicant@wlan0.service

[Service]
Type=forking
ExecStartPre=/bin/sleep 10
ExecStartPre=/sbin/dhclient -r wlan0
ExecStart=/sbin/dhclient wlan0
RemainAfterExit=yes
Restart=on-failure
RestartSec=10

[Install]
WantedBy=multi-user.target
EOL'

# Enable the DHCP service
sudo systemctl enable wlan0-dhcp.service
```

#### 6.3 Create udev Rule for Interface Auto-Up

```bash
# Create udev rule to automatically bring up wlan0
sudo bash -c 'cat > /etc/udev/rules.d/70-wlan0-up.rules << EOL
ACTION=="add", SUBSYSTEM=="net", KERNEL=="wlan0", RUN+="/sbin/ip link set %k up"
EOL'
```

#### 6.4 Configure NetworkManager to Ignore wlan0 (CRITICAL)

**This step is essential to prevent conflicts between NetworkManager and wpa_supplicant:**

```bash
# Create NetworkManager configuration to ignore wlan0
sudo bash -c 'cat > /etc/NetworkManager/conf.d/10-ignore-wlan0.conf << EOL
[keyfile]
unmanaged-devices=interface-name:wlan0
EOL'

# Restart NetworkManager to apply the change
sudo systemctl restart NetworkManager
```

## Verification

After setup, verify the connection:

```bash
# Check interface status and IP
ip addr show wlan0

# Test internet connectivity
ping -c 3 8.8.8.8

# Check wpa_supplicant status
sudo wpa_cli -i wlan0 status
```

## Files Created/Modified

1. **`/etc/wpa_supplicant/wpa_supplicant-wlan0.conf`** - WiFi configuration
2. **`/etc/systemd/system/wlan0-dhcp.service`** - Custom DHCP service
3. **`/etc/udev/rules.d/70-wlan0-up.rules`** - Interface auto-up rule  
4. **`/etc/NetworkManager/conf.d/10-ignore-wlan0.conf`** - NetworkManager exclusion

## Services Enabled

1. **`wpa_supplicant@wlan0.service`** - Handles WiFi authentication
2. **`wlan0-dhcp.service`** - Handles IP address assignment

## Boot Sequence

1. **udev rule** brings up wlan0 interface when detected
2. **wpa_supplicant@wlan0** service starts and connects to WiFi
3. **wlan0-dhcp** service waits 10 seconds then requests IP via DHCP
4. **Connection established** and ready for use

## Troubleshooting

### Common Issue: NetworkManager Conflict

**Symptoms:**
- `wpa_supplicant@wlan0.service` fails with "ctrl_iface exists and seems to be in use" error
- `wlan0-dhcp.service` times out trying to get DHCP
- wlan0 shows no IP address despite services appearing to run

**Root Cause:**
Both NetworkManager and wpa_supplicant are trying to control wlan0 simultaneously, causing control interface conflicts and race conditions.

**Solution:**
1. Configure NetworkManager to ignore wlan0 (see step 6.4 above)
2. Clean up and restart services:

```bash
# Clean up any conflicting processes
sudo pkill wpa_supplicant
sudo rm -f /var/run/wpa_supplicant/wlan0

# Set wlan0 as unmanaged by NetworkManager
sudo nmcli device set wlan0 managed false

# Restart services
sudo systemctl restart wpa_supplicant@wlan0.service
sudo systemctl restart wlan0-dhcp.service
```

### Check Service Status
```bash
sudo systemctl status wpa_supplicant@wlan0.service
sudo systemctl status wlan0-dhcp.service
```

### Manual Connection Test
```bash
# Kill existing processes
sudo pkill wpa_supplicant
sudo pkill dhclient

# Test manual connection
sudo ip link set wlan0 up
sudo wpa_supplicant -B -i wlan0 -c /etc/wpa_supplicant/wpa_supplicant-wlan0.conf
sudo dhclient wlan0
```

### View Logs
```bash
journalctl -u wpa_supplicant@wlan0.service
journalctl -u wlan0-dhcp.service
```

## Why This Approach?

- **NetworkManager Issues:** `nmcli` was showing wlan0 as "unavailable" despite working hardware
- **Direct Control:** `wpa_supplicant` provides direct control over WiFi authentication
- **Reliability:** Systemd services ensure automatic startup and dependency management
- **Persistence:** Configuration survives reboots and system updates
- **Conflict Prevention:** Explicitly managing which service controls wlan0 prevents race conditions

## Network Details

- **SSID:** Livebox6-B05B
- **Security:** WPA2-PSK
- **IP Assignment:** DHCP
- **Assigned IP:** 192.168.1.77/24
- **Interface:** wlan0 (MAC: 78:22:88:af:97:b7)

---

*This setup ensures reliable WiFi connectivity that persists across system reboots without relying on NetworkManager, and prevents conflicts between network management services.*
