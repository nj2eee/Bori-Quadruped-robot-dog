#!/bin/bash
set -eu
cd "$(dirname "$0")/../.."
case "${1:-terrain}" in
    terrain) name="Bori Live"; mode=live; purpose="terrain and stair edge" ;;
    ball) name="Bori Ball"; mode=ball; purpose="yellow ball" ;;
    *) echo "Usage: bash tools/hp_mac/build.sh [terrain|ball]" >&2; exit 2 ;;
esac
dest="$name.app/Contents"
mkdir -p "$dest/MacOS"
cat > "$dest/Info.plist" <<PLIST
<?xml version="1.0" encoding="UTF-8"?>
<plist version="1.0"><dict>
<key>CFBundleIdentifier</key><string>local.bori.hp.$mode</string>
<key>CFBundleName</key><string>$name</string>
<key>CFBundleExecutable</key><string>BoriLive</string>
<key>CFBundlePackageType</key><string>APPL</string>
<key>NSCameraUsageDescription</key><string>Show the HP Webcam 1300 with local $purpose overlays. No recording.</string>
</dict></plist>
PLIST
swiftc -O -module-cache-path /private/tmp/bori-swift-modules tools/hp_mac/main.swift -o "$dest/MacOS/BoriLive"
codesign --force --sign - "$name.app"
