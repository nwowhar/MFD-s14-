#!/bin/bash
# hotspot_setup.sh — Configure Pi as WiFi hotspot "S14MFD"
# Run once: sudo bash hotspot_setup.sh
# Phone connects to S14MFD (password: sr20det)
# Then browse to http://192.168.4.1:8080

echo "Setting up S14MFD WiFi hotspot..."
apt-get update -q
apt-get install -y hostapd dnsmasq
systemctl stop hostapd dnsmasq 2>/dev/null
cat >> /etc/dhcpcd.conf << 'EOF'
interface wlan0
    static ip_address=192.168.4.1/24
    nohook wpa_supplicant
EOF
cat > /etc/dnsmasq.conf << 'EOF'
interface=wlan0
dhcp-range=192.168.4.2,192.168.4.20,255.255.255.0,24h
domain=local
address=/s14mfd.local/192.168.4.1
EOF
cat > /etc/hostapd/hostapd.conf << 'EOF'
interface=wlan0
driver=nl80211
ssid=S14MFD
hw_mode=g
channel=7
wmm_enabled=0
macaddr_acl=0
auth_algs=1
wpa=2
wpa_passphrase=sr20det
wpa_key_mgmt=WPA-PSK
rsn_pairwise=CCMP
EOF
echo 'DAEMON_CONF="/etc/hostapd/hostapd.conf"' >> /etc/default/hostapd
systemctl unmask hostapd
systemctl enable hostapd dnsmasq
echo "Done! SSID: S14MFD | Password: sr20det | URL: http://192.168.4.1:8080"
echo "Reboot to activate."
