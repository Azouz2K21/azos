#!/bin/sh
# Lets the user "pilot" turn this Pi off without a password. Nothing else.
set -e
T=$(mktemp)
echo 'pilot ALL=(root) NOPASSWD: /usr/bin/systemctl poweroff' > "$T"
visudo -cqf "$T"
install -m 0440 -o root -g root "$T" /etc/sudoers.d/020_pilot_poweroff
rm -f "$T"
echo "  DONE. The Pi can now be turned off without a password."
