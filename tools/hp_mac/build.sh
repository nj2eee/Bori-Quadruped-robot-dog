#!/bin/bash
set -eu
cd "$(dirname "$0")/../.."
dest='Bori Live.app/Contents'
mkdir -p "$dest/MacOS"
cat > "$dest/Info.plist" <<'PLIST'
<?xml version="1.0" encoding="UTF-8"?>
<plist version="1.0"><dict>
<key>CFBundleIdentifier</key><string>local.bori.hp.live</string>
<key>CFBundleName</key><string>Bori Live</string>
<key>CFBundleExecutable</key><string>BoriLive</string>
<key>CFBundlePackageType</key><string>APPL</string>
<key>NSCameraUsageDescription</key><string>Show the HP Webcam 1300 with local terrain and stair edge overlays. No recording.</string>
</dict></plist>
PLIST
swiftc -O -module-cache-path /private/tmp/bori-swift-modules tools/hp_mac/main.swift -o "$dest/MacOS/BoriLive"
codesign --force --sign - "Bori Live.app"
