#!/bin/bash
set -eu
cd "$(dirname "$0")"
export PATH="$JAVA_HOME/bin:$BUILD_TOOLS:$PATH"
python3 dependencies.py
work=$(mktemp -d)
mkdir -p "$work/assets" "$work/classes"
cp ZXing-LICENSE.txt "$work/assets/"
cp ../{icon-192.png,index.html,control.js,model.js,bori.mesh} "$work/assets/"
sed 's/<html lang="en">/<html lang="en" data-android="true">/' ../index.html > "$work/assets/index.html"
cp speech/local-english.zip "$work/assets/english.zip"
cp speech/NOTICE.txt "$work/assets/"
for lib in jna vosk; do
    unzip -p "speech/$lib.aar" classes.jar > "$work/$lib.jar"
    unzip -qo "speech/$lib.aar" 'jni/arm64-v8a/*' 'jni/armeabi-v7a/*' 'jni/x86_64/*' 'jni/x86/*' -d "$work"
done
mv "$work/jni" "$work/lib"
aapt2 compile --dir res -o "$work/res.zip"
aapt2 link -0 zip -o "$work/app.apk" -I "$ANDROID_JAR" --manifest AndroidManifest.xml -A "$work/assets" "$work/res.zip"
javac --release 8 -cp "$ANDROID_JAR:$work/vosk.jar:$work/jna.jar:zxing-core-3.5.3.jar" -d "$work/classes" Pilot.java Discovery.java Scanner.java OfflineVoice.java Update.java UpdateFile.java
d8 --min-api 26 --lib "$ANDROID_JAR" --output "$work" "$work"/classes/org/bori/performance/*.class zxing-core-3.5.3.jar "$work/vosk.jar" "$work/jna.jar"
(cd "$work"; zip -qr app.apk classes.dex lib)
zipalign -f 4 "$work/app.apk" "$work/aligned.apk"
apksigner sign --ks "$SIGN_DIR/bori.p12" --ks-pass "file:$SIGN_DIR/pass" --out "$OUTPUT" "$work/aligned.apk"
apksigner verify --verbose --print-certs "$OUTPUT"
aapt2 dump badging "$OUTPUT" | head -14
